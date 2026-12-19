/**
  ******************************************************************************
  * @file    stepper.c
  * @brief   42 步进电机（TB6600）开环角度控制
  *
  * 原理：
  *   - TIM1 用 1MHz 计数，更新中断里翻转 STEP 引脚
  *   - 脉冲频率 f = rpm * 3200 / 60，ARR = 1e6 / (2f)（单位 us）
  *   - 走固定步数 = 固定角度；角度精度来自细分，没有编码器反馈
  ******************************************************************************
  */
#include "stepper.h"
#include "main.h"

#define STEP_PORT   GPIOB
#define STEP_PIN    GPIO_PIN_13     /* 原 FL 电机 IN2，PWM+DIR 驱动板不用 */
#define DIR_PORT    GPIOB
#define DIR_PIN     GPIO_PIN_14     /* 原 FR 电机 IN2 */

static volatile int32_t s_left;      /* 剩余脉冲数 */
static volatile int32_t s_pos;       /* 累计位置（步） */
static volatile int8_t  s_dir;       /* +1 正转，-1 反转 */
static volatile uint8_t s_level;     /* STEP 当前电平 */
static volatile uint8_t s_done;      /* 移动完成事件 */

void Step_Init(void)
{
    GPIO_InitTypeDef gpio = {0};

    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_TIM1_CLK_ENABLE();

    gpio.Pin = STEP_PIN | DIR_PIN;
    gpio.Mode = GPIO_MODE_OUTPUT_OD;   /* 开漏：共阳 5V 光耦，高阻=LED 熄灭 */
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOB, &gpio);

    /* 空闲释放（高阻），光耦不导通 */
    HAL_GPIO_WritePin(STEP_PORT, STEP_PIN, GPIO_PIN_SET);
    HAL_GPIO_WritePin(DIR_PORT, DIR_PIN, GPIO_PIN_SET);

    /* TIM1：72MHz / 72 = 1MHz，ARR 决定翻转间隔 */
    TIM1->PSC = 71;
    TIM1->ARR = 500;                 /* 默认 1kHz 翻转 = 500Hz 步进 */
    TIM1->CNT = 0;
    TIM1->DIER |= TIM_DIER_UIE;      /* 开更新中断 */
    TIM1->CR1 |= TIM_CR1_CEN;

    HAL_NVIC_SetPriority(TIM1_UP_IRQn, 2, 0);
    HAL_NVIC_EnableIRQ(TIM1_UP_IRQn);
}

/* rpm -> 半周期计数（us），1MHz 定时器 */
static uint16_t Step_ArrFromRpm(uint16_t rpm)
{
    uint32_t f;
    uint32_t arr;

    if (rpm < 1)
    {
        rpm = 1;
    }
    if (rpm > 200)
    {
        rpm = 200;
    }

    f = (uint32_t)rpm * STEP_PER_REV / 60u;   /* 步进频率 Hz */
    arr = 500000ul / f;                        /* 1MHz / (2f) */
    if (arr < 5)
    {
        arr = 5;                               /* 高电平 >=5us */
    }
    if (arr > 60000ul)
    {
        arr = 60000ul;
    }
    return (uint16_t)arr;
}

void Step_MoveAngle(float deg, uint16_t rpm)
{
    int32_t steps;

    /* 角度 -> 步数（四舍五入） */
    steps = (int32_t)(deg * (float)STEP_PER_REV / 360.0f +
                      (deg >= 0.0f ? 0.5f : -0.5f));
    if (steps == 0)
    {
        return;
    }

    s_dir = (steps > 0) ? 1 : -1;
    /* 开漏 + 共阳：拉低 = 光耦点亮。正转 DIR 点亮，反转释放 */
    HAL_GPIO_WritePin(DIR_PORT, DIR_PIN,
                      (s_dir > 0) ? GPIO_PIN_RESET : GPIO_PIN_SET);

    s_left = (steps > 0) ? steps : -steps;
    s_level = 1;                        /* 从释放状态开始，第一拍拉低 */
    s_done = 0;

    TIM1->ARR = Step_ArrFromRpm(rpm);
    TIM1->CNT = 0;
    TIM1->SR = (uint16_t)~TIM_SR_UIF;   /* 清更新标志 */
}

void Step_Stop(void)
{
    s_left = 0;
    HAL_GPIO_WritePin(STEP_PORT, STEP_PIN, GPIO_PIN_SET);   /* 释放光耦 */
}

int32_t Step_GetPos(void)
{
    return s_pos;
}

void Step_Zero(void)
{
    s_pos = 0;
}

uint8_t Step_IsBusy(void)
{
    return (s_left > 0) ? 1 : 0;
}

uint8_t Step_TakeDone(void)
{
    if (s_done)
    {
        s_done = 0;
        return 1;
    }
    return 0;
}

/* TIM1 更新中断：每 ARR 微秒翻转一次 STEP（开漏，低=光耦点亮） */
void TIM1_UP_IRQHandler(void)
{
    if (TIM1->SR & TIM_SR_UIF)
    {
        TIM1->SR = (uint16_t)~TIM_SR_UIF;

        if (s_left <= 0)
        {
            return;
        }

        if (s_level)
        {
            /* 释放 -> 拉低：光耦点亮，脉冲开始 */
            HAL_GPIO_WritePin(STEP_PORT, STEP_PIN, GPIO_PIN_RESET);
            s_level = 0;
        }
        else
        {
            /* 拉低 -> 释放：完成一个完整脉冲 */
            HAL_GPIO_WritePin(STEP_PORT, STEP_PIN, GPIO_PIN_SET);
            s_level = 1;
            s_left--;
            s_pos += s_dir;              /* 位置累计 */
            if (s_left == 0)
            {
                s_done = 1;              /* 主循环发现后回 DONE */
            }
        }
    }
}
