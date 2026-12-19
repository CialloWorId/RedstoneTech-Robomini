/**
  ******************************************************************************
  * esp32_ctrl.ino —— ESP32 直连松甲四路编码器电机驱动模块（TCP 远程控制版）
  *
  * 任务四：底盘闭环调速 + 串口显示四轮实测速度（SPD 行）
  * 任务五：WiFi TCP 远程控制（电脑连热点，TCP 8080，mc 帧 + CRC16）
  *
  * 独立单文件工程（不动队友仓库 ESP32_TCPserver），帧格式/命令字和迁移版一致，
  * 配 E:\1\esp32_tcp_test.py 联调：
  *   python esp32_tcp_test.py <ESP32_IP> status
  *   python esp32_tcp_test.py <ESP32_IP> drive 50 0 0 2
  *   python esp32_tcp_test.py <ESP32_IP> demo
  *
  * 接线（ESP32-CAM，板子照片方向：摄像头朝上、SD 槽在下，左排从上往下：
  *   5V, GND, IO12, IO13, IO15, IO14, IO2, IO4）：
  *   IO14（左排第6根）-> 模块 RX；IO13（左排第4根）<- 模块 TX；GND -> 模块 GND
  *   （实测标准方向；若以后发现方向反了，把下面两个宏对调即可，不用动线）
  *   供电：5V 脚 <- 5V 电源（模块 UART 的 5V 不接）
  *   先拆掉 C8T6 的 PB10/PB11 到模块的线
  *
  * TCP 帧：'m' 'c' | LEN(1B) | DATA(LEN B) | CRC16/MODBUS(2B, 低字节在前)
  * DATA 命令（应答 = 命令字 | 0x80）：
  *   0x01 vx vy w   速度指令，int8 -100~100（100 = 满速）；100ms 内至少一条，500ms 没来自动停
  *   0x02           急停并锁定（锁定期间 0x01 忽略）   应答 [0x82, 1]
  *   0x03           解除急停                           应答 [0x83, 1]
  *   0x04           查询状态                           应答 [0x84, on, lock,
  *                                                       s0L,s0H ... s3L,s3H]（11B，int16 小端 mm/s）
  *
  * Arduino IDE：开发板选 AI Thinker ESP32-CAM，无需额外库。
  ******************************************************************************
  */
#include <WiFi.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

/* ======================= 配置（按你的环境改这里） ======================= */
static const char *WIFI_SSID = "YOUR_2.4G_HOTSPOT_SSID";  /* 改成自己的 2.4GHz 热点名 */
static const char *WIFI_PASS = "YOUR_WIFI_PASSWORD";
static const uint16_t TCP_PORT = 8080;

#define PIN_MOTOR_RX   13       /* 接模块 TX 的那根线（排针 IO13） */
#define PIN_MOTOR_TX   14       /* 接模块 RX 的那根线（排针 IO14） */

/* 机械参数（和 C8T6 版 motor4ch.c 一致） */
static const float WHEEL_MM       = 65.0f;  /* 轮子直径 mm */
static const int   ENC_LINES      = 11;     /* 编码器线数 */
static const int   GEAR_RATIO     = 30;     /* 减速比 */
static const int   QUAD           = 4;      /* 模块按 4 倍频计数 */
static const int   PARAM_WHEEL_CM = 7;      /* 发给模块的轮径参数（整数 cm，65mm 填 7） */
static const float MAX_MPS        = 0.6f;   /* 指令 100 对应的车速 m/s（模块上限 1.0） */

#define MOTOR_BAUD           115200
#define MOTOR_CAR_PERIOD_MS  50     /* $Car 下发周期：20ms 连发会把模块回包挤丢（C8T6 实测） */
#define MOTOR_ENC_PERIOD_MS  100    /* 编码器读取周期 */
#define MOTOR_ONLINE_MS      500    /* 超过多久没收到编码器回包算模块掉线 */
#define CTRL_ACCEL_PER_S     1.2f   /* 指令斜坡：每秒最多变化 1.2（0→满速约 0.83s） */
#define CTRL_TIMEOUT_MS      500    /* 多久没收到速度指令自动停车 */

/* 命令字 */
#define CMD_SET_VELOCITY 0x01
#define CMD_STOP         0x02
#define CMD_RESUME       0x03
#define CMD_GET_STATUS   0x04
#define CMD_GET_DEBUG    0x05     /* 调试：应答 [0x85, rx字节数 uint32 小端] */
#define CMD_GET_RAW      0x06     /* 调试：应答 [0x86, 开机以来收到的前 48 字节原文] */
#define RSP_BIT          0x80
#define PROTO_MAX_DATA   64

/* 一圈脉冲数 = 线数 × 减速比 × 4 倍频 = 1320；20ms 计数 -> m/s */
static const float COUNTS_PER_REV = (float)(ENC_LINES * GEAR_RATIO * QUAD);
static const float COUNT_TO_MPS = 50.0f / COUNTS_PER_REV * (3.14159265f * WHEEL_MM / 1000.0f);
/* 模块轮径只能填整数 cm（65mm 填 7），闭环目标会偏慢 6.5/7，下发前乘回来 */
static const float CMD_CAL = (float)PARAM_WHEEL_CM * 10.0f / WHEEL_MM;
#define CMD_LIMIT 1.0f

/* ======================= 电机模块状态 ======================= */
static int16_t  s_pulse[4];     /* 最近一次 20ms 脉冲计数 A~D */
static float    s_speed[4];     /* 换算后的轮速 m/s */
static bool     s_seen = false; /* 收到过有效编码器回包 */
static uint32_t s_last_rx = 0;  /* 最近一次有效回包时刻 */
static bool     s_cfg_pending = false;  /* 模块刚上线/重连，下一拍补发配置 */
static uint32_t s_rx_bytes = 0;         /* 调试：Serial2 累计收到的字节数（0=模块没回/线没通） */
static uint8_t  s_rx_log[48];           /* 调试：开机以来收到的前 48 字节原文 */
static uint8_t  s_rx_log_len = 0;

static char    s_line[96];
static uint8_t s_len = 0;
static bool    s_in = false;

/* ======================= 控制状态 ======================= */
static float s_vx_tgt = 0, s_vy_tgt = 0, s_w_tgt = 0;   /* 目标指令（-1~1） */
static float s_vx_now = 0, s_vy_now = 0, s_w_now = 0;   /* 斜坡后的实际下发指令 */
static bool  s_lock = false;                            /* 急停锁定 */
static uint32_t s_last_cmd = 0;                         /* 最近一次收到速度指令的时刻 */
static uint32_t s_ramp_tick = 0;
static uint32_t s_car_tick = 0;
static uint32_t s_enc_tick = 0;
static uint32_t s_log_tick = 0;

/* ======================= 网络状态 ======================= */
static WiFiServer server(TCP_PORT);
static WiFiClient client;
static bool     tcp_connected = false;
static uint8_t  rx_buf[512];
static size_t   rx_len = 0;
static uint8_t  tx_frame[PROTO_MAX_DATA + 5];

/* ======================= 小工具 ======================= */
static float clampf(float v, float lo, float hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

static float absf(float v)
{
    return (v < 0.0f) ? -v : v;
}

/* 斜坡一步：cur 每次最多向 target 靠近 step */
static float rampStep(float cur, float target, float step)
{
    float d = target - cur;

    if (d >  step) d =  step;
    if (d < -step) d = -step;
    return cur + d;
}

/* ======================= 松甲四路驱动模块（UART2） ======================= */
static bool parseInt16(const char **pp, int16_t *out)
{
    const char *p = *pp;
    int32_t val = 0;
    int32_t sign = 1;
    uint8_t digits = 0;

    if (*p == '-')
    {
        sign = -1;
        p++;
    }
    else if (*p == '+')
    {
        p++;
    }
    while (*p >= '0' && *p <= '9')
    {
        val = val * 10 + (*p - '0');
        p++;
        digits++;
    }
    if (digits == 0)
    {
        return false;
    }
    *out = (int16_t)(sign * val);
    *pp = p;
    return true;
}

/* 处理一整行（$ 开头，! 在 motorPoll 攒行时已去掉）：$MOTOR_4CH_Encoder_20ms:a,b,c,d! */
static void motorHandleLine(const char *line)
{
    static const char kPrefix[] = "$MOTOR_4CH_Encoder_20ms:";
    const char *p;
    int16_t v[4];
    uint8_t i;

    if (strncmp(line, kPrefix, sizeof(kPrefix) - 1) != 0)
    {
        return;                 /* 不是编码器回包（SET_OK 之类）直接忽略 */
    }
    p = line + sizeof(kPrefix) - 1;
    for (i = 0; i < 4; i++)
    {
        if (!parseInt16(&p, &v[i]))
        {
            return;
        }
        if (i < 3)
        {
            if (*p != ',')
            {
                return;
            }
            p++;
        }
    }
    if (*p != '\0' && *p != '!')    /* 行尾有多余字符（畸形回包，如 0,,0,0）整行丢弃 */
    {
        return;
    }

    /* 模块刚上电/掉线重连（间隔超过 MOTOR_ONLINE_MS）：补发一次配置 */
    if (!s_seen || (millis() - s_last_rx) > MOTOR_ONLINE_MS)
    {
        s_cfg_pending = true;
    }
    for (i = 0; i < 4; i++)
    {
        s_pulse[i] = v[i];
        s_speed[i] = (float)v[i] * COUNT_TO_MPS;
    }
    s_seen = true;
    s_last_rx = millis();
}

/* 下发配置：电机类型 520、编码器极性 0、轮径/线数/减速比 */
static void motorSendConfig(void)
{
    Serial2.print("$MOTOR_4CH_SET:0!");                     /* 电机类型 0=520 1=TT 2=310 */
    delay(15);                                              /* 等模块回完 ACK 再发下一条（5ms 会把 ACK/解析挤乱） */
    Serial2.print("$MOTOR_4CH_SET_ENCPDER_POLARITY:0!");    /* 编码器 AB 相极性 0=默认 1=取反 */
    delay(15);
    Serial2.printf("$MOTOR_PARAM:%d,%d,%d!", PARAM_WHEEL_CM, ENC_LINES, GEAR_RATIO);
    delay(10);
}

/* 读 Serial2 字节流，按 $ ... ! 攒行；模块重连时补发配置 */
static void motorPoll(void)
{
    while (Serial2.available())
    {
        char c = (char)Serial2.read();
        s_rx_bytes++;
        if (s_rx_log_len < sizeof(s_rx_log))
        {
            s_rx_log[s_rx_log_len++] = (uint8_t)c;
        }

        if (c == '$')
        {
            s_len = 0;
            s_in = true;
            s_line[s_len++] = c;
        }
        else if (s_in)
        {
            if (c == '!')
            {
                s_in = false;
                s_line[s_len] = '\0';
                motorHandleLine(s_line);
            }
            else if (c == '\r' || c == '\n')
            {
                /* 回包之间可能夹换行，忽略 */
            }
            else if (s_len < sizeof(s_line) - 2)
            {
                s_line[s_len++] = c;
            }
            else
            {
                s_in = false;   /* 一行太长，丢掉重新找 '$' */
            }
        }
    }

    if (s_cfg_pending)
    {
        s_cfg_pending = false;
        motorSendConfig();
    }
}

/* 麦轮逆运动学 + 归一化 + 下发 $Car:fl,fr,rl,rr!（闭环，单位 m/s） */
static void motorSendCar(float vx, float vy, float w)
{
    float fl, fr, rl, rr, m, k;

    /* x 向前，y 向左，w 逆时针 */
    fl = vx - vy - w;           /* 左前 A */
    fr = vx + vy + w;           /* 右前 B */
    rl = vx + vy - w;           /* 左后 C */
    rr = vx - vy + w;           /* 右后 D */

    /* 合成后超过 1 就四轮等比缩小，方向不变、不超速 */
    m = absf(fl);
    if (absf(fr) > m) m = absf(fr);
    if (absf(rl) > m) m = absf(rl);
    if (absf(rr) > m) m = absf(rr);
    if (m > 1.0f)
    {
        fl /= m;
        fr /= m;
        rl /= m;
        rr /= m;
    }

    /* 归一化值 -> m/s，再补偿轮径取整带来的固定比例差 */
    k = MAX_MPS * CMD_CAL;
    fl = clampf(fl * k, -CMD_LIMIT, CMD_LIMIT);
    fr = clampf(fr * k, -CMD_LIMIT, CMD_LIMIT);
    rl = clampf(rl * k, -CMD_LIMIT, CMD_LIMIT);
    rr = clampf(rr * k, -CMD_LIMIT, CMD_LIMIT);

    Serial2.printf("$Car:%.3f,%.3f,%.3f,%.3f!", fl, fr, rl, rr);
}

static bool motorOnline(void)
{
    if (!s_seen)
    {
        return false;
    }
    return (millis() - s_last_rx) <= MOTOR_ONLINE_MS;
}

/* ======================= mc 帧（'m' 'c' | LEN | DATA | CRC16/MODBUS 小端） ======================= */
static uint16_t crc16(const uint8_t *data, size_t len)
{
    uint16_t crc = 0xFFFF;

    for (size_t i = 0; i < len; i++)
    {
        crc ^= data[i];
        for (int b = 0; b < 8; b++)
        {
            if (crc & 1)
            {
                crc = (uint16_t)((crc >> 1) ^ 0xA001);
            }
            else
            {
                crc >>= 1;
            }
        }
    }
    return crc;
}

static void sendData(const uint8_t *data, uint8_t len)
{
    size_t n;

    if (!tcp_connected || len > PROTO_MAX_DATA)
    {
        return;
    }
    tx_frame[0] = 'm';
    tx_frame[1] = 'c';
    tx_frame[2] = len;
    if (len > 0)
    {
        memcpy(tx_frame + 3, data, len);
    }
    uint16_t crc = crc16(tx_frame, 3 + len);
    tx_frame[3 + len] = (uint8_t)(crc & 0xFF);
    tx_frame[4 + len] = (uint8_t)((crc >> 8) & 0xFF);

    n = 3 + (size_t)len + 2;
    if (client.write(tx_frame, n) != n)
    {
        client.stop();
        tcp_connected = false;
        rx_len = 0;
        Serial.println("TCP write failed, closed");
    }
}

/* 处理一条命令 DATA（见文件头命令表） */
static void handlePacket(const uint8_t *data, uint8_t len)
{
    uint8_t rsp[11];

    if (len < 1)
    {
        return;
    }

    switch (data[0])
    {
    case CMD_SET_VELOCITY:
        if (len < 4)
        {
            return;                 /* [0x01, vx, vy, w] 不够长，丢弃 */
        }
        if (s_lock)
        {
            return;                 /* 急停锁定中忽略速度指令 */
        }
        s_vx_tgt = clampf((float)(int8_t)data[1] / 100.0f, -1.0f, 1.0f);
        s_vy_tgt = clampf((float)(int8_t)data[2] / 100.0f, -1.0f, 1.0f);
        s_w_tgt  = clampf((float)(int8_t)data[3] / 100.0f, -1.0f, 1.0f);
        s_last_cmd = millis();
        break;

    case CMD_STOP:
        s_lock = true;
        s_vx_tgt = 0.0f;
        s_vy_tgt = 0.0f;
        s_w_tgt = 0.0f;
        rsp[0] = CMD_STOP | RSP_BIT;
        rsp[1] = 1;
        sendData(rsp, 2);
        Serial.println("STOP locked");
        break;

    case CMD_RESUME:
        s_lock = false;
        s_last_cmd = millis();
        rsp[0] = CMD_RESUME | RSP_BIT;
        rsp[1] = 1;
        sendData(rsp, 2);
        Serial.println("RESUME");
        break;

    case CMD_GET_STATUS:
        rsp[0] = CMD_GET_STATUS | RSP_BIT;
        rsp[1] = motorOnline() ? 1 : 0;
        rsp[2] = s_lock ? 1 : 0;
        for (uint8_t i = 0; i < 4; i++)
        {
            int16_t mm = (int16_t)(s_speed[i] * 1000.0f);
            rsp[3 + i * 2] = (uint8_t)(mm & 0xFF);
            rsp[4 + i * 2] = (uint8_t)((mm >> 8) & 0xFF);
        }
        sendData(rsp, 11);
        break;

    case CMD_GET_DEBUG:
        rsp[0] = CMD_GET_DEBUG | RSP_BIT;
        rsp[1] = (uint8_t)(s_rx_bytes & 0xFF);
        rsp[2] = (uint8_t)((s_rx_bytes >> 8) & 0xFF);
        rsp[3] = (uint8_t)((s_rx_bytes >> 16) & 0xFF);
        rsp[4] = (uint8_t)((s_rx_bytes >> 24) & 0xFF);
        sendData(rsp, 5);
        break;

    case CMD_GET_RAW:
    {
        uint8_t buf[1 + 48];
        buf[0] = CMD_GET_RAW | RSP_BIT;
        memcpy(&buf[1], s_rx_log, s_rx_log_len);
        sendData(buf, (uint8_t)(1 + s_rx_log_len));
        break;
    }

    default:
        break;                      /* 未知命令忽略 */
    }
}

/* 把 TCP 收到的字节流喂进解包器：找 'mc' 帧头、验 LEN/CRC、粘包半包都处理 */
static void rxFeed(const uint8_t *in, size_t n)
{
    size_t pos = 0;

    if (rx_len + n > sizeof(rx_buf))
    {
        rx_len = 0;                 /* 异常溢出，清空重来 */
    }
    if (n > sizeof(rx_buf))
    {
        return;
    }
    memcpy(rx_buf + rx_len, in, n);
    rx_len += n;

    while (pos + 5 <= rx_len)
    {
        uint8_t len;
        size_t total;
        uint16_t crc, got;

        if (rx_buf[pos] != 'm' || rx_buf[pos + 1] != 'c')
        {
            pos++;
            continue;
        }
        len = rx_buf[pos + 2];
        if (len > PROTO_MAX_DATA)
        {
            pos++;
            continue;
        }
        total = 3 + (size_t)len + 2;
        if (pos + total > rx_len)
        {
            break;                  /* 半包，等后面字节 */
        }
        crc = crc16(&rx_buf[pos], 3 + len);
        got = (uint16_t)(rx_buf[pos + 3 + len] | (rx_buf[pos + 4 + len] << 8));
        if (crc != got)
        {
            pos++;                  /* CRC 错，前进 1 字节重新找帧头 */
            continue;
        }
        handlePacket(&rx_buf[pos + 3], len);
        pos += total;
    }

    if (pos > 0)
    {
        memmove(rx_buf, rx_buf + pos, rx_len - pos);
        rx_len -= pos;
    }
}

/* ======================= 网络任务（在主循环里轮询） ======================= */
static void netPoll(void)
{
    static bool server_started = false;

    if (WiFi.status() != WL_CONNECTED)
    {
        if (server_started)
        {
            server_started = false;
            server.end();
            Serial.println("WiFi lost, reconnecting...");
        }
        if (tcp_connected)
        {
            client.stop();
            tcp_connected = false;
            rx_len = 0;
            Serial.println("TCP closed (WiFi lost)");
        }
        return;
    }

    if (!server_started)
    {
        server.begin();
        server_started = true;
        String ip = WiFi.localIP().toString();
        Serial.print("WiFi connected, IP: ");
        Serial.println(ip);
        Serial.printf("TCP server on %u, run: python esp32_tcp_test.py %s status\n",
                      (unsigned)TCP_PORT, ip.c_str());
    }

    if (tcp_connected && !client.connected())
    {
        client.stop();
        tcp_connected = false;
        rx_len = 0;
        Serial.println("TCP client disconnected");
    }

    WiFiClient newClient = server.accept();
    if (newClient)
    {
        if (tcp_connected)
        {
            client.stop();
            Serial.println("new TCP client replaces old");
        }
        client = newClient;
        client.setNoDelay(true);
        tcp_connected = true;
        rx_len = 0;
        Serial.print("TCP client connected: ");
        Serial.println(client.remoteIP().toString().c_str());
    }

    if (tcp_connected)
    {
        while (client.available() > 0)
        {
            uint8_t buf[128];
            int avail = client.available();
            int n = client.read(buf, avail > (int)sizeof(buf) ? (int)sizeof(buf) : avail);
            if (n <= 0)
            {
                break;
            }
            rxFeed(buf, (size_t)n);
        }
    }
}

/* ======================= 初始化 ======================= */
void setup(void)
{
    Serial.begin(115200);
    delay(200);

    /* 松甲模块 UART2 */
    Serial2.begin(MOTOR_BAUD, SERIAL_8N1, PIN_MOTOR_RX, PIN_MOTOR_TX);
    delay(50);
    motorSendConfig();
    Serial.println("motor4ch config sent");
    delay(100);                     /* 等模块把配置 ACK 回完，再进主循环发 $Car/READ */

    /* WiFi 连电脑热点（STA 模式，只支持 2.4GHz） */
    WiFi.persistent(false);
    WiFi.mode(WIFI_STA);
    WiFi.setSleep(false);
    WiFi.setAutoReconnect(true);
    WiFi.begin(WIFI_SSID, WIFI_PASS);
    Serial.printf("WiFi connecting to \"%s\" ...\n", WIFI_SSID);
}

/* ======================= 主循环 ======================= */
void loop(void)
{
    uint32_t now = millis();

    /* 1. 网络：WiFi / TCP 连接、收包解帧 */
    netPoll();

    /* 2. 读模块回包（模块上线/重连时补发配置） */
    motorPoll();

    /* 3. 安全：TCP 断开 -> 目标清零并解锁；超时没速度指令 -> 目标清零（斜坡减速） */
    if (!tcp_connected)
    {
        s_lock = false;
        s_vx_tgt = 0.0f;
        s_vy_tgt = 0.0f;
        s_w_tgt = 0.0f;
    }
    if ((now - s_last_cmd) > CTRL_TIMEOUT_MS)
    {
        s_vx_tgt = 0.0f;
        s_vy_tgt = 0.0f;
        s_w_tgt = 0.0f;
    }

    /* 4. 指令斜坡（同 C8T6 的 1.2/s）：连续平滑加减速，起步/停车不冲 */
    uint32_t dt = now - s_ramp_tick;
    if (dt > 100)
    {
        dt = 20;                    /* 首次/异常间隔，按一拍算 */
    }
    if (dt > 0)
    {
        s_ramp_tick = now;
        float step = CTRL_ACCEL_PER_S * ((float)dt / 1000.0f);
        s_vx_now = rampStep(s_vx_now, s_vx_tgt, step);
        s_vy_now = rampStep(s_vy_now, s_vy_tgt, step);
        s_w_now  = rampStep(s_w_now,  s_w_tgt,  step);
    }

    /* 5. 每 50ms 下发 $Car（闭环），每 100ms 读一次 20ms 编码器计数 */
    if ((now - s_car_tick) >= MOTOR_CAR_PERIOD_MS)
    {
        s_car_tick = now;
        motorSendCar(s_vx_now, s_vy_now, s_w_now);
    }
    if ((now - s_enc_tick) >= MOTOR_ENC_PERIOD_MS)
    {
        s_enc_tick = now;
        Serial2.print("$MOTOR_4CH_READ:encoder_20ms!");
    }

    /* 6. 每 1s 串口打印四轮实测速度（任务四：串口显示转速） */
    if ((now - s_log_tick) >= 1000)
    {
        s_log_tick = now;
        Serial.printf("SPD %d %d %d %d mm/s %s%s rx=%lu\n",
                      (int)(s_speed[0] * 1000.0f), (int)(s_speed[1] * 1000.0f),
                      (int)(s_speed[2] * 1000.0f), (int)(s_speed[3] * 1000.0f),
                      motorOnline() ? "OK" : "--", s_lock ? " LOCK" : "",
                      (unsigned long)s_rx_bytes);
    }

    delay(2);
}
