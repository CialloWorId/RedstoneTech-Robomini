/**
  ******************************************************************************
  * @file    motor4ch.c
  * @brief   松甲科技 四路编码器电机驱动模块（UART 115200）
  *
  * 两种下发模式（二选一，改下面的 MOTOR4CH_USE_OPENLOOP）：
  *   开环：$Car_Pwm:fl,fr,rl,rr!     范围 -1~1，占空比比例，不依赖编码器
  *   闭环：$Car:fl,fr,rl,rr!         范围 -1~1 m/s，靠模块的编码器反馈
  *
  * 查询：$MOTOR_4CH_READ:encoder_20ms!
  * 回包：$MOTOR_4CH_Encoder_20ms:a,b,c,d!     四个电机 20ms 脉冲计数
  *
  * 中断只负责收 1 字节进环形缓冲，解析全在主循环 Motor4Ch_Poll 里做
  ******************************************************************************
  */
#include "motor4ch.h"
#include "main.h"
#include "usart.h"
#include <string.h>

/* ======================= 模式选择 ======================= */
/* 1 = 开环 $Car_Pwm（本模块编码器计数异常时的保底方案）
   0 = 闭环 $Car（模块编码器正常时用这个） */
#define MOTOR4CH_USE_OPENLOOP 0

/* ======================= 机械参数（按你的车改这里） ======================= */
#define MOTOR_WHEEL_MM        65.0f   /* 轮子直径 mm */
#define MOTOR_ENC_LINES       11      /* 编码器线数（一圈霍尔脉冲数） */
#define MOTOR_GEAR_RATIO      30      /* 减速比 */
#define MOTOR_QUAD            4       /* 模块按 4 倍频计数 */
#define MOTOR_PARAM_WHEEL_CM  7       /* 发给模块的轮径参数，只能填整数 cm，65mm 填 7 */
#define MOTOR_MAX_MPS         0.6f    /* 闭环：mcC 里 1.0 对应的车速 m/s（模块上限 1.0） */
#define MOTOR_MAX_PWM         1.0f    /* 开环：mcC 里 1.0 对应的占空比（0~1） */
#define MOTOR_DEADZONE        0.22f   /* 开环死区补偿：越过静摩擦需要的最低占空比（轮子不转就调大，起步猛就调小） */

/* 一圈脉冲数 = 线数 × 减速比 × 4 倍频，例如 11×30×4 = 1320 */
#define MOTOR_COUNTS_PER_REV  ((float)(MOTOR_ENC_LINES * MOTOR_GEAR_RATIO * MOTOR_QUAD))
/* 20ms 计数 -> m/s：计数 × 50 次/秒 ÷ 一圈计数 × 轮子周长(m) */
#define MOTOR_COUNT_TO_MPS    (50.0f / MOTOR_COUNTS_PER_REV * \
                               (3.14159265f * MOTOR_WHEEL_MM / 1000.0f))
/* 模块轮径只能填整数 cm（65mm 填 7），闭环目标会偏慢 6.5/7，下发前乘回来 */
#define MOTOR_CMD_CAL         ((float)MOTOR_PARAM_WHEEL_CM * 10.0f / MOTOR_WHEEL_MM)
#define MOTOR_CMD_LIMIT       1.0f    /* 模块 $Car / $Car_Pwm 上限 ±1 */

#define MOTOR_RING_SIZE       128

/* ---------------- USART3 接收环形缓冲（中断写，主循环读） ---------------- */
static volatile uint8_t  s_ring[MOTOR_RING_SIZE];
static volatile uint16_t s_head;
static volatile uint16_t s_tail;
static uint8_t s_rx;

/* ---------------- 回包按行组装 ---------------- */
static char    s_line[96];
static uint8_t s_len;
static uint8_t s_in;            /* 1 = 已收到 '$'，正在攒一行 */

/* ---------------- 解析结果 ---------------- */
static int16_t  s_pulse[4];     /* 最近一次 20ms 脉冲计数 A~D */
static float    s_speed[4];     /* 换算后的轮速 m/s */
static uint8_t  s_seen;         /* 收到过有效回包 */
static uint32_t s_last_rx;      /* 最近一次有效回包时刻 */
static uint8_t  s_cfg_pending;  /* 1 = 模块刚上线/重连，下一拍补发配置 */

static void ring_push(uint8_t b)
{
    uint16_t next = (uint16_t)((s_head + 1) % MOTOR_RING_SIZE);

    if (next != s_tail)         /* 满了丢新字节 */
    {
        s_ring[s_head] = b;
        s_head = next;
    }
}

static int ring_pop(uint8_t *b)
{
    if (s_head == s_tail)
    {
        return 0;
    }
    *b = s_ring[s_tail];
    s_tail = (uint16_t)((s_tail + 1) % MOTOR_RING_SIZE);
    return 1;
}

static void uart3_tx(const char *s, uint16_t len)
{
    HAL_UART_Transmit(&huart3, (uint8_t *)s, len, 10);
}

static float absf(float v)
{
    return (v < 0.0f) ? -v : v;
}

#if MOTOR4CH_USE_OPENLOOP
/* 开环死区补偿：|v| 越小叠加的补偿越少（0~0.15 渐增到 MOTOR_DEADZONE），
   让低速段轮子能连续转、不出现"卡住-猛冲" */
static float deadzone(float v)
{
    float a = absf(v);
    float dz;

    if (a <= 0.02f)
    {
        return 0.0f;
    }
    if (a > 1.0f)
    {
        a = 1.0f;
    }
    dz = MOTOR_DEADZONE * (a / 0.15f);
    if (dz > MOTOR_DEADZONE)
    {
        dz = MOTOR_DEADZONE;
    }
    return ((v >= 0.0f) ? 1.0f : -1.0f) * (dz + (1.0f - MOTOR_DEADZONE) * a);
}
#endif

/* ---------------- 数字格式化（不引 printf，省 Flash） ---------------- */
static char *put_uint(char *p, uint32_t v)
{
    char tmp[10];
    uint8_t n = 0;

    do
    {
        tmp[n++] = (char)('0' + (v % 10u));
        v /= 10u;
    } while (v != 0u);

    while (n != 0u)
    {
        *p++ = tmp[--n];
    }
    return p;
}

static char *put_uint3(char *p, uint32_t v)   /* 固定 3 位，不足补 0 */
{
    *p++ = (char)('0' + ((v / 100u) % 10u));
    *p++ = (char)('0' + ((v / 10u) % 10u));
    *p++ = (char)('0' + (v % 10u));
    return p;
}

/* 数值写成 "0.123" / "-0.500"，保留 3 位小数（闭环单位 m/s，开环单位 0~1） */
static char *put_fixed3(char *p, float v)
{
    int32_t m = (int32_t)(v * 1000.0f + (v >= 0.0f ? 0.5f : -0.5f));

    if (m < 0)
    {
        *p++ = '-';
        m = -m;
    }
    p = put_uint(p, (uint32_t)(m / 1000));
    *p++ = '.';
    p = put_uint3(p, (uint32_t)(m % 1000));
    return p;
}

/* ---------------- 回包解析 ---------------- */
static uint8_t parse_int16(const char **pp, int16_t *out)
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
        return 0;
    }
    *out = (int16_t)(sign * val);
    *pp = p;
    return 1;
}

/* 处理一整行（$ 开头，! 在 Motor4Ch_Poll 攒行时已去掉）：
   $MOTOR_4CH_Encoder_20ms:a,b,c,d! */
static void handle_line(const char *line)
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
        if (!parse_int16(&p, &v[i]))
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
    if (*p != '\0' && *p != '!')
    {
        return;
    }
    /* 模块刚上电/掉线重连（间隔超过 500ms）：补发一次配置 */
    if (!s_seen || (HAL_GetTick() - s_last_rx) > 500)
    {
        s_cfg_pending = 1;
    }
    for (i = 0; i < 4; i++)
    {
        s_pulse[i] = v[i];
        s_speed[i] = (float)v[i] * MOTOR_COUNT_TO_MPS;
    }
    s_seen = 1;
    s_last_rx = HAL_GetTick();
}

/* 下发模块配置：电机类型 520、编码器极性 0、轮径/线数/减速比 */
static void send_config(void)
{
    char buf[40];
    char *p;

    /* 电机类型：0=520  1=TT  2=310 */
    p = buf;
    memcpy(p, "$MOTOR_4CH_SET:", 15);
    p += 15;
    *p++ = '0';
    *p++ = '!';
    uart3_tx(buf, (uint16_t)(p - buf));
    HAL_Delay(10);

    /* 编码器 AB 相极性：0=默认  1=取反 */
    p = buf;
    memcpy(p, "$MOTOR_4CH_SET_ENCPDER_POLARITY:", 32);
    p += 32;
    *p++ = '0';
    *p++ = '!';
    uart3_tx(buf, (uint16_t)(p - buf));
    HAL_Delay(10);

    /* 轮径(cm，整数)、编码器线数、减速比 */
    p = buf;
    memcpy(p, "$MOTOR_PARAM:", 13);
    p += 13;
    p = put_uint(p, (uint32_t)MOTOR_PARAM_WHEEL_CM);
    *p++ = ',';
    p = put_uint(p, (uint32_t)MOTOR_ENC_LINES);
    *p++ = ',';
    p = put_uint(p, (uint32_t)MOTOR_GEAR_RATIO);
    *p++ = '!';
    uart3_tx(buf, (uint16_t)(p - buf));
}

/* ---------------- 对外接口 ---------------- */
void Motor4Ch_Init(void)
{
    s_head = 0;
    s_tail = 0;
    s_len = 0;
    s_in = 0;
    s_seen = 0;
    s_cfg_pending = 0;
    memset(s_pulse, 0, sizeof(s_pulse));
    memset(s_speed, 0, sizeof(s_speed));

    /* 先挂接收，后面模块的回包才收得到 */
    HAL_UART_Receive_IT(&huart3, &s_rx, 1);

    send_config();
    HAL_Delay(10);
}

void Motor4Ch_SetVelocity(float vx, float vy, float w)
{
    float fl, fr, rl, rr, m, k;
    char buf[48];
    char *p;

    /* 模块刚上线/重连：先把电机类型和参数补发一遍 */
    if (s_cfg_pending)
    {
        s_cfg_pending = 0;
        send_config();
    }

    /* 麦轮逆运动学：x 向前，y 向左，w 逆时针 */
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

#if MOTOR4CH_USE_OPENLOOP
    /* 开环：先做死区补偿（低速连续），再乘最大占空比 */
    fl = deadzone(fl);
    fr = deadzone(fr);
    rl = deadzone(rl);
    rr = deadzone(rr);
    k = MOTOR_MAX_PWM;
#else
    /* 闭环：归一化值 -> m/s，再补偿轮径取整带来的固定比例差 */
    k = MOTOR_MAX_MPS * MOTOR_CMD_CAL;
#endif
    fl *= k;
    fr *= k;
    rl *= k;
    rr *= k;

    if (fl >  MOTOR_CMD_LIMIT) fl =  MOTOR_CMD_LIMIT;
    if (fl < -MOTOR_CMD_LIMIT) fl = -MOTOR_CMD_LIMIT;
    if (fr >  MOTOR_CMD_LIMIT) fr =  MOTOR_CMD_LIMIT;
    if (fr < -MOTOR_CMD_LIMIT) fr = -MOTOR_CMD_LIMIT;
    if (rl >  MOTOR_CMD_LIMIT) rl =  MOTOR_CMD_LIMIT;
    if (rl < -MOTOR_CMD_LIMIT) rl = -MOTOR_CMD_LIMIT;
    if (rr >  MOTOR_CMD_LIMIT) rr =  MOTOR_CMD_LIMIT;
    if (rr < -MOTOR_CMD_LIMIT) rr = -MOTOR_CMD_LIMIT;

    /* 组帧：$Car_Pwm:fl,fr,rl,rr! 或 $Car:fl,fr,rl,rr! */
    p = buf;
#if MOTOR4CH_USE_OPENLOOP
    memcpy(p, "$Car_Pwm:", 9);
    p += 9;
#else
    memcpy(p, "$Car:", 5);
    p += 5;
#endif
    p = put_fixed3(p, fl);
    *p++ = ',';
    p = put_fixed3(p, fr);
    *p++ = ',';
    p = put_fixed3(p, rl);
    *p++ = ',';
    p = put_fixed3(p, rr);
    *p++ = '!';
    uart3_tx(buf, (uint16_t)(p - buf));
}

void Motor4Ch_RequestEncoder(void)
{
    static const char kCmd[] = "$MOTOR_4CH_READ:encoder_20ms!";

    uart3_tx(kCmd, (uint16_t)(sizeof(kCmd) - 1));
}

void Motor4Ch_Poll(void)
{
    uint8_t b;

    while (ring_pop(&b))
    {
        if (b == '$')
        {
            s_len = 0;
            s_in = 1;
            s_line[s_len++] = (char)b;
        }
        else if (s_in)
        {
            if (b == '!')
            {
                s_in = 0;
                s_line[s_len] = '\0';
                handle_line(s_line);
            }
            else if (b == '\r' || b == '\n')
            {
                /* 回包之间可能夹换行，忽略 */
            }
            else if (s_len < sizeof(s_line) - 2)
            {
                s_line[s_len++] = (char)b;
            }
            else
            {
                s_in = 0;       /* 一行太长，丢掉重新找 '$' */
            }
        }
    }
}

int16_t Motor4Ch_GetPulse(uint8_t i)
{
    return (i < 4) ? s_pulse[i] : 0;
}

float Motor4Ch_GetSpeed(uint8_t i)
{
    return (i < 4) ? s_speed[i] : 0.0f;
}

uint8_t Motor4Ch_IsOnline(void)
{
    if (!s_seen)
    {
        return 0;
    }
    return ((HAL_GetTick() - s_last_rx) <= 500) ? 1 : 0;
}

/* ---------------- 中断入口（由 mc_protocol.c 的 HAL 回调转发） ---------------- */
void Motor4Ch_RxCplt(void)
{
    ring_push(s_rx);
    HAL_UART_Receive_IT(&huart3, &s_rx, 1);    /* 必须重新武装 */
}

void Motor4Ch_ErrorIrq(void)
{
    HAL_UART_Receive_IT(&huart3, &s_rx, 1);
}
