/**
  ******************************************************************************
  * @file    mc_protocol.c
  * @brief   mc 帧解析：帧头 "mc"、负载不定长、\n 或 # 结尾
  *
  * 分层：
  *   中断：收 1 字节 -> 入环形缓冲 -> 重新武装接收
  *   主循环：Mc_Poll 取字节喂状态机 -> 完整帧就解析
  *   状态机：WAIT_M -> WAIT_C -> COLLECT -> 结束符
  ******************************************************************************
  */
#include "mc_protocol.h"
#include "main.h"
#include "usart.h"
#include <string.h>

#define MC_REPLY        1       /* 1=回 OK/ERR，0=静默 */
#define MC_BUF_SIZE     64      /* 负载最大 63 字节 */
#define MC_RING_SIZE    128     /* 环形缓冲深度 */
#define MC_IDLE_MS      100     /* 半帧超过 100ms 自动丢弃 */

/* ---------------- 环形缓冲（中断写、主循环读） ---------------- */
static volatile uint8_t  s_ring[MC_RING_SIZE];
static volatile uint16_t s_head;
static volatile uint16_t s_tail;

static uint8_t s_rx1;           /* USART1 单字节接收缓存 */
static uint8_t s_rx2;           /* USART2 单字节接收缓存 */

static UART_HandleTypeDef *s_reply_uart = &huart1;   /* 回给命令来源端口 */

static void ring_push(uint8_t b)
{
    uint16_t next = (uint16_t)((s_head + 1) % MC_RING_SIZE);

    if (next != s_tail)             /* 满了丢新字节 */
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
    s_tail = (uint16_t)((s_tail + 1) % MC_RING_SIZE);
    return 1;
}

/* ---------------- 状态机 ---------------- */
typedef enum
{
    ST_WAIT_M = 0,   /* 等帧头第一个字节 'm' */
    ST_WAIT_C,       /* 等帧头第二个字节 'c' */
    ST_COLLECT       /* 收集不定长负载直到结束符 */
} McState;

static McState  s_st;
static char     s_buf[MC_BUF_SIZE];
static uint8_t  s_idx;
static uint32_t s_last_byte;

static McCmd    s_pending;       /* 解析结果暂存，Mc_Poll 取走 */
static uint8_t  s_pending_valid;

static void reply(const char *s)
{
#if MC_REPLY
    UART_HandleTypeDef *h = (s_reply_uart != 0) ? s_reply_uart : &huart1;

    HAL_UART_Transmit(h, (uint8_t *)s, (uint16_t)strlen(s), 20);
#else
    (void)s;
#endif
}

/* ---------------- 数字解析 ---------------- */
static int parse_int(const char **pp, int *out)
{
    const char *p = *pp;
    int sign = 1;
    int val = 0;
    int digits = 0;

    while (*p == ' ' || *p == ',' || *p == '\t')
    {
        p++;
    }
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
    *out = sign * val;
    *pp = p;
    return 1;
}

static int parse_float(const char **pp, float *out)
{
    const char *p = *pp;
    int sign = 1;
    int digits = 0;
    float val = 0.0f;
    float scale = 0.1f;

    while (*p == ' ' || *p == ',' || *p == '\t')
    {
        p++;
    }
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
        val = val * 10.0f + (float)(*p - '0');
        p++;
        digits++;
    }
    if (*p == '.')
    {
        p++;
        while (*p >= '0' && *p <= '9')
        {
            val += (float)(*p - '0') * scale;
            scale *= 0.1f;
            p++;
            digits++;
        }
    }
    if (digits == 0)
    {
        return 0;
    }
    *out = sign * val;
    *pp = p;
    return 1;
}

static float clampf(float v, float lo, float hi)
{
    if (v < lo)
    {
        return lo;
    }
    if (v > hi)
    {
        return hi;
    }
    return v;
}

/* ---------------- 命令处理 ---------------- */

/* s 指向负载第一个字符（不含 "mc"，不含结尾 \n） */
static void handle_frame(const char *s)
{
    if (s[0] == 'S' || s[0] == 's')          /* mcS,90,90,90,90 */
    {
        int v[4];
        int i;
        const char *p = s + 1;

        for (i = 0; i < 4; i++)
        {
            if (!parse_int(&p, &v[i]) || v[i] < 0 || v[i] > 180)
            {
                reply("ERR\r\n");
                return;
            }
        }
        for (i = 0; i < 4; i++)
        {
            s_pending.servo[i] = v[i];
        }
        s_pending.servo_valid = 1;
        s_pending_valid = 1;
        reply("OK\r\n");
    }
    else if (s[0] == 'C' || s[0] == 'c')     /* mcC,0.5,0,-0.3,90 */
    {
        float f[3];
        int sv;
        int i;
        const char *p = s + 1;

        for (i = 0; i < 3; i++)
        {
            if (!parse_float(&p, &f[i]))
            {
                reply("ERR\r\n");
                return;
            }
        }
        if (!parse_int(&p, &sv))
        {
            reply("ERR\r\n");
            return;
        }
        s_pending.vx = clampf(f[0], -1.0f, 1.0f);
        s_pending.vy = clampf(f[1], -1.0f, 1.0f);
        s_pending.w  = clampf(f[2], -1.0f, 1.0f);
        if (sv < 0)
        {
            sv = 0;
        }
        if (sv > 180)
        {
            sv = 180;
        }
        s_pending.servo0 = sv;
        s_pending.chassis_valid = 1;
        s_pending_valid = 1;
        reply("OK\r\n");
    }
    else if (s[0] == 'T' || s[0] == 't')     /* mcT,800  调每段过渡时长 */
    {
        int ms;
        const char *p = s + 1;

        if (!parse_int(&p, &ms) || ms < 0)
        {
            reply("ERR\r\n");
            return;
        }
        if (ms > 0 && ms < 100)              /* 100~5000ms，0=用表默认 */
        {
            ms = 100;
        }
        if (ms > 5000)
        {
            ms = 5000;
        }
        s_pending.move_ms = (uint16_t)ms;
        s_pending.move_valid = 1;
        s_pending_valid = 1;
        reply("OK\r\n");
    }
    else if (s[0] == 'J' || s[0] == 'j')     /* mcJ,x1,y1,x2,y2  摇杆四轴 */
    {
        int v[4];
        int i;
        const char *p = s + 1;

        for (i = 0; i < 4; i++)
        {
            if (!parse_int(&p, &v[i]))
            {
                reply("ERR\r\n");
                return;
            }
            if (v[i] < -100)
            {
                v[i] = -100;
            }
            if (v[i] > 100)
            {
                v[i] = 100;
            }
        }
        for (i = 0; i < 4; i++)
        {
            s_pending.axis[i] = v[i];
        }
        s_pending.joy_valid = 1;
        s_pending_valid = 1;
        /* 摇杆 50Hz 连发时不回 OK，避免刷屏和抢回复端口 */
    }
    else if (s[0] == 'K' || s[0] == 'k')     /* mcK,move,hold,a0,a1,a2,a3 追加关键帧 */
    {
        int t[6];
        int i;
        const char *p = s + 1;

        for (i = 0; i < 6; i++)
        {
            if (!parse_int(&p, &t[i]))
            {
                reply("ERR\r\n");
                return;
            }
        }
        /* move/hold 限幅，角度 0~180 */
        if (t[0] < 0)
        {
            t[0] = 0;
        }
        if (t[0] > 10000)
        {
            t[0] = 10000;
        }
        if (t[1] < 0)
        {
            t[1] = 0;
        }
        if (t[1] > 10000)
        {
            t[1] = 10000;
        }
        s_pending.key_move = (uint16_t)t[0];
        s_pending.key_hold = (uint16_t)t[1];
        for (i = 0; i < 4; i++)
        {
            if (t[2 + i] < 0)
            {
                t[2 + i] = 0;
            }
            if (t[2 + i] > 180)
            {
                t[2 + i] = 180;
            }
            s_pending.key_a[i] = t[2 + i];
        }
        s_pending.key_valid = 1;
        s_pending_valid = 1;
        reply("OK\r\n");
    }
    else if (s[0] == 'Q' || s[0] == 'q')     /* mcQ 清空动作队列并停止 */
    {
        s_pending.clear_valid = 1;
        s_pending_valid = 1;
        reply("OK\r\n");
    }
    else if (s[0] == 'Z' || s[0] == 'z')     /* mcZ,<deg>,<rpm> 步进角度 */
    {
        float deg;
        int rpm;
        const char *p = s + 1;

        if (!parse_float(&p, &deg) || !parse_int(&p, &rpm))
        {
            reply("ERR\r\n");
            return;
        }
        if (rpm < 0)
        {
            rpm = 0;
        }
        if (rpm > 200)
        {
            rpm = 200;
        }
        s_pending.z_deg = deg;
        s_pending.z_rpm = (uint16_t)rpm;
        s_pending.z_valid = 1;
        s_pending_valid = 1;
        reply("OK\r\n");
    }
    else
    {
        reply("ERR\r\n");
    }
}

/* 每收到 1 字节喂给状态机 */
static void feed_byte(uint8_t b)
{
    s_last_byte = HAL_GetTick();

    switch (s_st)
    {
    case ST_WAIT_M:
        if (b == 'm')
        {
            s_st = ST_WAIT_C;
        }
        break;

    case ST_WAIT_C:
        if (b == 'c')
        {
            s_st = ST_COLLECT;
            s_idx = 0;
        }
        else
        {
            s_st = (b == 'm') ? ST_WAIT_C : ST_WAIT_M;   /* "mmc" 也能同步 */
        }
        break;

    case ST_COLLECT:
        if (b == '\n' || b == '#')          /* 帧结束 */
        {
            s_buf[s_idx] = '\0';
            handle_frame(s_buf);
            s_st = ST_WAIT_M;
        }
        else if (b == '\r')                 /* 忽略 \r\n 里的 \r */
        {
        }
        else if (s_idx < MC_BUF_SIZE - 1)   /* 不定长：能装多少装多少 */
        {
            s_buf[s_idx++] = (char)b;
        }
        else                                /* 超长：整帧丢弃 */
        {
            s_st = ST_WAIT_M;
            reply("ERR\r\n");
        }
        break;

    default:
        s_st = ST_WAIT_M;
        break;
    }
}

/* ---------------- 对外接口 ---------------- */

void Mc_Init(void)
{
    s_head = 0;
    s_tail = 0;
    s_st = ST_WAIT_M;
    s_idx = 0;
    s_last_byte = HAL_GetTick();
    memset(&s_pending, 0, sizeof(s_pending));
    s_pending_valid = 0;

    HAL_UART_Receive_IT(&huart1, &s_rx1, 1);
    HAL_UART_Receive_IT(&huart2, &s_rx2, 1);
}

int Mc_Poll(McCmd *out)
{
    uint8_t b;

    /* 半帧卡住超过 100ms：丢弃，重新找帧头 */
    if (s_st == ST_COLLECT && (HAL_GetTick() - s_last_byte > MC_IDLE_MS))
    {
        s_st = ST_WAIT_M;
    }

    while (ring_pop(&b))
    {
        feed_byte(b);
    }

    if (s_pending_valid)
    {
        *out = s_pending;
        s_pending.servo_valid = 0;
        s_pending.chassis_valid = 0;
        s_pending.move_valid = 0;
        s_pending.joy_valid = 0;
        s_pending.key_valid = 0;
        s_pending.clear_valid = 0;
        s_pending.z_valid = 0;
        s_pending_valid = 0;
        return 1;
    }
    return 0;
}

/* 主动往命令来源串口发一行 */
void Mc_SendLine(const char *s)
{
    reply(s);
}

/* ---------------- 中断入口 ---------------- */

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1)
    {
        s_reply_uart = &huart1;
        ring_push(s_rx1);
        HAL_UART_Receive_IT(&huart1, &s_rx1, 1);     /* 必须重新武装 */
    }
    else if (huart->Instance == USART2)
    {
        s_reply_uart = &huart2;
        ring_push(s_rx2);
        HAL_UART_Receive_IT(&huart2, &s_rx2, 1);
    }
}

/* 溢出/帧错误后重新挂接收，避免串口假死 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1)
    {
        HAL_UART_Receive_IT(&huart1, &s_rx1, 1);
    }
    else if (huart->Instance == USART2)
    {
        HAL_UART_Receive_IT(&huart2, &s_rx2, 1);
    }
}
