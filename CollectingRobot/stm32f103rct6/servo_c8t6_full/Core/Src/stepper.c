/**
 * stepper.c - TB6600 升级版 + 42 步进电机（STM32F103C8T6）
 *
 * 原理：
 *   TIM1 只做 1MHz 时基，不开 PWM 通道；
 *   每次更新中断翻转一次 STEP 电平，两次中断 = 一个完整脉冲；
 *   所以 STEP 频率 = TIM1 更新频率 / 2。
 *
 *   ARR = 1MHz / (2 * f_step) - 1
 *   例如 f_step = 2000Hz -> ARR = 249，更新 4kHz，STEP 2kHz。
 *
 * 接线（整合版）：
 *   PA12 -> TB6600 PUL+
 *   PA15 -> TB6600 DIR+
 *   TB6600 ENA+ 硬接 3.3V/5V，ENA- 接 GND（常使能）
 *   PC14/PC15 留给上下限位开关
 *
 * 注意：
 *   如果工程里已有 HAL_TIM_PeriodElapsedCallback()，
 *   不要重复定义，把本文件末尾的 TIM1 分支合并进去。
 */

#include "stepper.h"
#include "tim.h"
#include "main.h"

/* ---------------- 引脚定义 ---------------- */
/* 改接线时只改这里；PA15 需要 CubeMX 的 Debug 选 Serial Wire。 */
#define STEP_PORT       GPIOA
#define STEP_PIN        GPIO_PIN_12
#define DIR_PORT        GPIOA
#define DIR_PIN         GPIO_PIN_15

/* 整合版把 TB6600 ENA+ 直接接 3.3V/5V（常使能），
 * 腾出 PC14/PC15 给上下限位开关。
 * 如果一定要软件控制 EN，把它改回 1，并重新分配限位引脚。 */
#define STEPPER_USE_EN  0

#if STEPPER_USE_EN
#define EN_PORT         GPIOC
#define EN_PIN          GPIO_PIN_14
#endif

/* TB6600 的 ENA 通常低电平使能；如果你的驱动器相反，改成 0。 */
#define EN_ACTIVE_LOW   1

/* 1 = 本文件自己定义 HAL_TIM_PeriodElapsedCallback；
 * 0 = 工程里已有回调，在现有回调里调用 Stepper_TIM1_IRQHandler()。 */
#define STEPPER_OWN_TIM_CALLBACK 1

/* 正方向反了：改成 -1，或者交换电机的 A+ / A- 两根线。 */
#define DIR_SIGN        1

/* TIM1 时基：72MHz / (71 + 1) = 1MHz。CubeMX 里 PSC 必须配 71。 */
#define STEP_TIMER_HZ   1000000UL

/* ---------------- 运行状态 ---------------- */
static volatile uint8_t  s_running;     /* 1 = 正在发脉冲 */
static volatile uint8_t  s_level;       /* STEP 当前电平：0/1 */
static volatile int32_t  s_remaining;   /* 剩余脉冲数；-1 = 连续转 */
static volatile int32_t  s_position;    /* 累计位置（脉冲，带符号） */
static volatile int8_t   s_dir;         /* 当前方向：+1 / -1 */

/* STEP 引脚输出，high=1 拉高。 */
static void step_pin(uint8_t high)
{
    HAL_GPIO_WritePin(STEP_PORT, STEP_PIN, high ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

/* TB6600 使能脚：按 EN_ACTIVE_LOW 决定电平。
 * STEPPER_USE_EN = 0 时 EN 硬接常使能，本函数空操作。 */
static void en_pin(uint8_t enabled)
{
#if STEPPER_USE_EN
#if EN_ACTIVE_LOW
    HAL_GPIO_WritePin(EN_PORT, EN_PIN, enabled ? GPIO_PIN_RESET : GPIO_PIN_SET);
#else
    HAL_GPIO_WritePin(EN_PORT, EN_PIN, enabled ? GPIO_PIN_SET : GPIO_PIN_RESET);
#endif
#else
    (void)enabled;
#endif
}

/* 根据 STEP 频率设置 TIM1 的 ARR。
 * f_step 限幅 100–10000Hz；ARR 太小会导致中断过于频繁。 */
static void set_timer_freq(uint16_t freq_hz)
{
    uint32_t arr;

    if (freq_hz < 100)
    {
        freq_hz = 100;
    }
    if (freq_hz > STEPPER_MAX_FREQ_HZ)
    {
        freq_hz = STEPPER_MAX_FREQ_HZ;
    }

    /* 两次更新 = 一个 STEP 周期，所以除以 2。 */
    arr = STEP_TIMER_HZ / (2UL * (uint32_t)freq_hz);
    if (arr < 2)
    {
        arr = 2;
    }

    __HAL_TIM_SET_AUTORELOAD(&htim1, arr - 1);
    __HAL_TIM_SET_COUNTER(&htim1, 0);
}

/* 启动一次运动：先停旧运动，设方向，等 DIR 建立，再开 TIM1 中断。 */
static void start_move(int32_t steps, int8_t dir, uint16_t freq_hz)
{
    Stepper_Stop();

    s_dir = dir;
    HAL_GPIO_WritePin(DIR_PORT, DIR_PIN,
                      (dir > 0) ? GPIO_PIN_SET : GPIO_PIN_RESET);

    s_remaining = steps;    /* -1 表示连续 */
    s_level = 0;
    step_pin(0);

    set_timer_freq(freq_hz);

    /* TB6600 要求 DIR 先稳定，再给第一个脉冲；1ms 足够。 */
    HAL_Delay(1);

    s_running = 1;
    HAL_TIM_Base_Start_IT(&htim1);
}

/* 初始化：定时器停、STEP/DIR 低、驱动器失能、位置清零。
 * 必须先调用 MX_TIM1_Init()。 */
void Stepper_Init(void)
{
    HAL_TIM_Base_Stop_IT(&htim1);

    s_running = 0;
    s_level = 0;
    s_remaining = 0;
    s_position = 0;
    s_dir = DIR_SIGN;

    step_pin(0);
    HAL_GPIO_WritePin(DIR_PORT, DIR_PIN, GPIO_PIN_RESET);
    en_pin(0);

    __HAL_TIM_SET_AUTORELOAD(&htim1, 999);
    __HAL_TIM_SET_COUNTER(&htim1, 0);
}

/* 使能/失能。失能前先停脉冲，防止停在半拍。 */
void Stepper_Enable(uint8_t enable)
{
    if (!enable)
    {
        Stepper_Stop();
    }
    en_pin(enable ? 1 : 0);
}

/* 走指定脉冲数：正数正转、负数反转；非阻塞。 */
void Stepper_MoveSteps(int32_t steps, uint16_t freq_hz)
{
    int8_t dir;

    if (steps == 0)
    {
        return;
    }

    /* DIR_SIGN 用于整体取反；abs(steps) 保证剩余脉冲为正数。 */
    dir = (steps > 0) ? (int8_t)DIR_SIGN : (int8_t)(-DIR_SIGN);
    start_move((steps > 0) ? steps : -steps, dir, freq_hz);
}

/* 按圈数走：1 圈 = 3200 脉冲（TB6600 16 细分）。 */
void Stepper_MoveRevolutions(float rev, uint16_t freq_hz)
{
    int32_t steps = (int32_t)(rev * (float)STEPPER_PULSES_PER_REV);
    Stepper_MoveSteps(steps, freq_hz);
}

/* 连续转：s_remaining = -1，ISR 里不递减，直到 Stepper_Stop()。 */
void Stepper_MoveContinuous(int8_t dir, uint16_t freq_hz)
{
    if (dir == 0)
    {
        Stepper_Stop();
        return;
    }
    start_move(-1, (dir > 0) ? (int8_t)DIR_SIGN : (int8_t)(-DIR_SIGN), freq_hz);
}

/* 停止：关 TIM1 中断、STEP 拉低、剩余清零；位置保留。 */
void Stepper_Stop(void)
{
    HAL_TIM_Base_Stop_IT(&htim1);
    s_running = 0;
    s_remaining = 0;
    s_level = 0;
    step_pin(0);
}

/* 运行中改速度：只改 ARR，下一个更新周期生效。 */
void Stepper_SetSpeed(uint16_t freq_hz)
{
    set_timer_freq(freq_hz);
}

uint8_t Stepper_IsBusy(void)
{
    return s_running;
}

int8_t Stepper_GetDirection(void)
{
    return s_running ? s_dir : 0;
}

int32_t Stepper_GetPosition(void)
{
    return s_position;
}

/**
 * TIM1 更新中断：翻转 STEP。
 * - 第 1 次：STEP 拉高；
 * - 第 2 次：STEP 拉低，形成一个完整脉冲，剩余数减 1、位置加 1；
 * - 剩余数到 0：停 TIM1；
 * - s_remaining < 0：连续模式，只累计位置，不停。
 *
 * 这个函数不检查 htim，谁调用它都只处理步进。
 * 如果工程里已有 HAL_TIM_PeriodElapsedCallback，
 * 在现有回调里判断 TIM1 后调用本函数即可。
 */
void Stepper_TIM1_IRQHandler(void)
{
    if (!s_running)
    {
        HAL_TIM_Base_Stop_IT(&htim1);
        return;
    }

    if (!s_level)
    {
        step_pin(1);
        s_level = 1;
    }
    else
    {
        step_pin(0);
        s_level = 0;

        if (s_remaining > 0)
        {
            s_remaining--;
            s_position += s_dir;

            if (s_remaining == 0)
            {
                s_running = 0;
                HAL_TIM_Base_Stop_IT(&htim1);
            }
        }
        else if (s_remaining < 0)
        {
            s_position += s_dir;   /* 连续模式 */
        }
    }
}

#if STEPPER_OWN_TIM_CALLBACK
/* 工程里没有其他定时器回调时，用这个默认实现。 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM1)
    {
        Stepper_TIM1_IRQHandler();
    }
}
#endif
