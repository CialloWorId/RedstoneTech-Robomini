#include "encoder.h"
#include "tim.h"
#include "main.h"

#define WHEEL_DIAMETER_MM  65.0f
#define WHEEL_CIRC_MM      (3.1415926f * WHEEL_DIAMETER_MM)
#define SPEED_WINDOW_MS    100

static const float k_counts_per_rev[ENC_COUNT] =
{
    1320.0f,   /* FL: 11 PPR x 4 x 30 */
    1320.0f,   /* FR */
    660.0f,    /* RL: EXTI A-phase both edges -> 11 x 2 x 30 */
    660.0f     /* RR */
};

static uint16_t s_last_tim[2];
static volatile int32_t s_total[ENC_COUNT];
static int32_t  s_speed_last_total[ENC_COUNT];
static float    s_speed[ENC_COUNT];
static uint32_t s_speed_tick;

void Encoder_Init(void)
{
    int i;

    HAL_TIM_Encoder_Start(&htim2, TIM_CHANNEL_ALL);
    HAL_TIM_Encoder_Start(&htim4, TIM_CHANNEL_ALL);

    s_last_tim[0] = (uint16_t)__HAL_TIM_GET_COUNTER(&htim2);
    s_last_tim[1] = (uint16_t)__HAL_TIM_GET_COUNTER(&htim4);

    for (i = 0; i < ENC_COUNT; i++)
    {
        s_total[i] = 0;
        s_speed_last_total[i] = 0;
        s_speed[i] = 0.0f;
    }
    s_speed_tick = HAL_GetTick();
}

void Encoder_Update(void)
{
    uint16_t now;
    int16_t  delta;
    uint32_t tick;
    int i;

    now = (uint16_t)__HAL_TIM_GET_COUNTER(&htim2);
    delta = (int16_t)(now - s_last_tim[0]);
    s_last_tim[0] = now;
    s_total[ENC_FL] += delta;

    now = (uint16_t)__HAL_TIM_GET_COUNTER(&htim4);
    delta = (int16_t)(now - s_last_tim[1]);
    s_last_tim[1] = now;
    s_total[ENC_FR] += delta;

    tick = HAL_GetTick();
    if (tick - s_speed_tick >= SPEED_WINDOW_MS)
    {
        float dt = (float)(tick - s_speed_tick) / 1000.0f;

        for (i = 0; i < ENC_COUNT; i++)
        {
            int32_t dcount = s_total[i] - s_speed_last_total[i];
            s_speed_last_total[i] = s_total[i];
            s_speed[i] = (float)dcount / k_counts_per_rev[i] * WHEEL_CIRC_MM / dt;
        }
        s_speed_tick = tick;
    }
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if (GPIO_Pin == GPIO_PIN_4)
    {
        s_total[ENC_RL] += HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_5) ? 1 : -1;
    }
    else if (GPIO_Pin == GPIO_PIN_8)
    {
        s_total[ENC_RR] += HAL_GPIO_ReadPin(GPIOA, GPIO_PIN_11) ? 1 : -1;
    }
}

int32_t Encoder_GetTotal(EncoderId id)
{
    if (id >= ENC_COUNT)
    {
        return 0;
    }
    return s_total[id];
}

float Encoder_GetSpeed(EncoderId id)
{
    if (id >= ENC_COUNT)
    {
        return 0.0f;
    }
    return s_speed[id];
}
