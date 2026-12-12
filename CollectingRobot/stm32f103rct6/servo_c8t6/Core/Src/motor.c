#include "motor.h"
#include "tim.h"
#include "main.h"

#define PWM_MAX  3599   /* TIM3: 72 MHz / (3599 + 1) = 20 kHz */

/* Flip a wheel here if it runs the wrong way (or swap its M+/M- wires). */
#define INVERT_FL  0
#define INVERT_FR  0
#define INVERT_RL  0
#define INVERT_RR  0

static float absf(float v)
{
    return (v < 0.0f) ? -v : v;
}

typedef struct
{
    GPIO_TypeDef *port_a;
    uint16_t      pin_a;
    GPIO_TypeDef *port_b;
    uint16_t      pin_b;
    uint32_t      channel;
    uint8_t       invert;
} MotorCfg;

static const MotorCfg k_cfg[MOTOR_COUNT] =
{
    {GPIOB, GPIO_PIN_12, GPIOB, GPIO_PIN_13, TIM_CHANNEL_1, INVERT_FL},
    {GPIOB, GPIO_PIN_14, GPIOB, GPIO_PIN_15, TIM_CHANNEL_2, INVERT_FR},
    {GPIOB, GPIO_PIN_3,  GPIOB, GPIO_PIN_4,  TIM_CHANNEL_3, INVERT_RL},
    {GPIOB, GPIO_PIN_5,  GPIOB, GPIO_PIN_2,  TIM_CHANNEL_4, INVERT_RR},
};

static void set_dir(const MotorCfg *m, uint8_t a, uint8_t b)
{
    HAL_GPIO_WritePin(m->port_a, m->pin_a, a ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(m->port_b, m->pin_b, b ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

void Motor_Init(void)
{
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_3);
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_4);
    Motor_StopAll();
}

void Motor_Set(MotorId id, float cmd)
{
    const MotorCfg *m;
    float c;
    int duty;

    if (id >= MOTOR_COUNT)
    {
        return;
    }
    m = &k_cfg[id];

    c = m->invert ? -cmd : cmd;
    if (c > 1.0f)
    {
        c = 1.0f;
    }
    if (c < -1.0f)
    {
        c = -1.0f;
    }

    if (c > 0.01f)
    {
        set_dir(m, 1, 0);
    }
    else if (c < -0.01f)
    {
        set_dir(m, 0, 1);
    }
    else
    {
        set_dir(m, 0, 0);
        c = 0.0f;
    }

    duty = (int)(absf(c) * (float)PWM_MAX + 0.5f);
    __HAL_TIM_SET_COMPARE(&htim3, m->channel, (uint32_t)duty);
}

void Motor_StopAll(void)
{
    int i;

    for (i = 0; i < MOTOR_COUNT; i++)
    {
        Motor_Set((MotorId)i, 0.0f);
    }
}
