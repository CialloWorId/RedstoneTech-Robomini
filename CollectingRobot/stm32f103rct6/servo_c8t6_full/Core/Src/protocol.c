#include "protocol.h"
#include "usart.h"
#include "main.h"
#include "ibus.h"

#define RING_SIZE         256
#define FRAME_MAX         64
#define FRAME_TIMEOUT_MS  300

typedef struct
{
    uint8_t b;
    uint8_t src;
} RxItem;

static volatile RxItem   s_ring[RING_SIZE];
static volatile uint16_t s_head = 0;
static volatile uint16_t s_tail = 0;

static char     s_frame[FRAME_MAX];
static uint16_t s_len = 0;
static uint8_t  s_in_frame = 0;
static uint8_t  s_src = 0;
static uint32_t s_last_tick = 0;

static uint8_t s_rx1;
static uint8_t s_rx2;
static uint8_t s_rx3;

static int ring_push(uint8_t src, uint8_t b)
{
    uint16_t next = (uint16_t)((s_head + 1) % RING_SIZE);
    if (next == s_tail)
    {
        return 0;
    }
    s_ring[s_head].b = b;
    s_ring[s_head].src = src;
    s_head = next;
    return 1;
}

static int ring_pop(RxItem *item)
{
    if (s_tail == s_head)
    {
        return 0;
    }
    item->b = s_ring[s_tail].b;
    item->src = s_ring[s_tail].src;
    s_tail = (uint16_t)((s_tail + 1) % RING_SIZE);
    return 1;
}

static int parse_float(const char **pp, float *out)
{
    const char *p = *pp;
    float sign = 1.0f;
    float value = 0.0f;
    float scale = 0.1f;
    int digits = 0;

    if (*p == '-')
    {
        sign = -1.0f;
        p++;
    }
    else if (*p == '+')
    {
        p++;
    }

    while (*p >= '0' && *p <= '9')
    {
        value = value * 10.0f + (float)(*p - '0');
        p++;
        digits++;
    }

    if (*p == '.')
    {
        p++;
        while (*p >= '0' && *p <= '9')
        {
            value += (float)(*p - '0') * scale;
            scale *= 0.1f;
            p++;
            digits++;
        }
    }

    if (digits == 0)
    {
        return 0;
    }

    *out = sign * value;
    *pp = p;
    return 1;
}

static int parse_int(const char **pp, int *out)
{
    const char *p = *pp;
    int sign = 1;
    int value = 0;
    int digits = 0;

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
        value = value * 10 + (*p - '0');
        p++;
        digits++;
    }

    if (digits == 0)
    {
        return 0;
    }

    *out = sign * value;
    *pp = p;
    return 1;
}

/* "vx,vy,w,servo" */
static int parse_c(const char *s, Cmd_t *out)
{
    const char *p = s;

    out->type = CMD_CHASSIS;

    if (!parse_float(&p, &out->vx)) return 0;
    if (*p++ != ',') return 0;
    if (!parse_float(&p, &out->vy)) return 0;
    if (*p++ != ',') return 0;
    if (!parse_float(&p, &out->w)) return 0;
    if (*p++ != ',') return 0;
    if (!parse_int(&p, &out->servo)) return 0;
    if (*p != '\0') return 0;

    if (out->servo < 0 || out->servo > 180) return 0;
    if (out->vx < -3.0f || out->vx > 3.0f) return 0;
    if (out->vy < -3.0f || out->vy > 3.0f) return 0;
    if (out->w < -3.0f || out->w > 3.0f) return 0;

    return 1;
}

/* "a2,a3,a6,a7" */
static int parse_s(const char *s, Cmd_t *out)
{
    const char *p = s;
    int i;

    out->type = CMD_SERVO;

    for (i = 0; i < 4; i++)
    {
        if (!parse_int(&p, &out->s[i])) return 0;
        if (out->s[i] < 0 || out->s[i] > 180) return 0;
        if (i < 3)
        {
            if (*p != ',') return 0;
            p++;
        }
    }

    if (*p != '\0') return 0;
    return 1;
}

/* "steps,freq" for $U / $D */
static int parse_step_pair(const char *s, Cmd_t *out, uint8_t cmd)
{
    const char *p = s;
    int steps;
    int freq;

    out->type = CMD_STEPPER;
    out->step_cmd = cmd;

    if (!parse_int(&p, &steps)) return 0;
    if (*p++ != ',') return 0;
    if (!parse_int(&p, &freq)) return 0;
    if (*p != '\0') return 0;

    /* 1 pulse .. 1,000,000 pulses; 100 .. 10000 pulses/s */
    if (steps < 1 || steps > 1000000) return 0;
    if (freq < 100 || freq > 10000) return 0;

    out->step_steps = (int32_t)steps;
    out->step_freq = freq;
    return 1;
}

static int parse_frame(const char *s, Cmd_t *out)
{
    if (s[0] == 'C' && s[1] == ',')
    {
        return parse_c(s + 2, out);
    }
    if (s[0] == 'S' && s[1] == ',')
    {
        return parse_s(s + 2, out);
    }
    if (s[0] == 'U' && s[1] == ',')
    {
        return parse_step_pair(s + 2, out, 'U');
    }
    if (s[0] == 'D' && s[1] == ',')
    {
        return parse_step_pair(s + 2, out, 'D');
    }
    if (s[0] == 'H' && s[1] == '\0')
    {
        out->type = CMD_STEPPER;
        out->step_cmd = 'H';
        return 1;
    }
    if (s[0] == 'P' && s[1] == '\0')
    {
        out->type = CMD_STEPPER;
        out->step_cmd = 'P';
        return 1;
    }
    if (s[0] == 'Z' && s[1] == '\0')
    {
        out->type = CMD_ESTOP;
        out->step_cmd = 'Z';
        return 1;
    }
    if (s[0] == 'R' && s[1] == '\0')
    {
        out->type = CMD_ESTOP;
        out->step_cmd = 'R';
        return 1;
    }
    return 0;
}

void Protocol_Init(void)
{
    s_head = 0;
    s_tail = 0;
    s_len = 0;
    s_in_frame = 0;
    HAL_UART_Receive_IT(&huart1, &s_rx1, 1);
    HAL_UART_Receive_IT(&huart2, &s_rx2, 1);
    HAL_UART_Receive_IT(&huart3, &s_rx3, 1);
}

void Protocol_RxByte(uint8_t src, uint8_t b)
{
    (void)ring_push(src, b);
}

int Protocol_Poll(Cmd_t *out)
{
    RxItem item;

    while (ring_pop(&item))
    {
        s_last_tick = HAL_GetTick();

        if (item.b == '$')
        {
            s_in_frame = 1;
            s_len = 0;
            s_src = item.src;
            continue;
        }

        if (!s_in_frame)
        {
            continue;
        }

        if (item.b == '#')
        {
            s_in_frame = 0;
            s_frame[s_len] = '\0';
            out->src = s_src;
            return parse_frame(s_frame, out) ? 1 : -1;
        }

        if (s_len >= FRAME_MAX - 1)
        {
            s_in_frame = 0;
            out->src = s_src;
            return -1;
        }

        s_frame[s_len++] = (char)item.b;
    }

    if (s_in_frame && (HAL_GetTick() - s_last_tick > FRAME_TIMEOUT_MS))
    {
        s_in_frame = 0;
        out->src = s_src;
        return -1;
    }

    return 0;
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance == USART1)
    {
        Protocol_RxByte(PROTO_SRC_USART1, s_rx1);
        HAL_UART_Receive_IT(&huart1, &s_rx1, 1);
    }
    else if (huart->Instance == USART2)
    {
        Protocol_RxByte(PROTO_SRC_USART2, s_rx2);
        HAL_UART_Receive_IT(&huart2, &s_rx2, 1);
    }
    else if (huart->Instance == USART3)
    {
        IBus_RxByte(s_rx3);
        HAL_UART_Receive_IT(&huart3, &s_rx3, 1);
    }
}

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
    else if (huart->Instance == USART3)
    {
        HAL_UART_Receive_IT(&huart3, &s_rx3, 1);
    }
}
