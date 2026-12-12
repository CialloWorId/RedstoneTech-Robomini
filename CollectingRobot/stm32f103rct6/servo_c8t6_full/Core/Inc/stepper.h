/**
 * stepper.h - TB6600 升级版 + 42 步进电机（STM32F103C8T6）
 *
 * 接线（整合版，必须共地）：
 *   PA12 -> TB6600 PUL+
 *   PA15 -> TB6600 DIR+
 *   TB6600 ENA+ 硬接 3.3V/5V，ENA- 接 GND（常使能）
 *   PC14/PC15 给上下限位开关，不再做 EN
 *   GND  -> PUL- / DIR- / ENA-
 *
 * 依赖：
 *   - CubeMX 先配置 TIM1：PSC=71（1MHz），开 TIM1 update interrupt；
 *   - main() 里先 MX_TIM1_Init()，再 Stepper_Init()。
 *
 * 脉冲当量：
 *   TB6600 拨 3200 脉冲/圈（16 细分），42 电机 200 整步/圈。
 *   如果拨码不是 3200，只改 STEPPER_PULSES_PER_REV。
 */
#ifndef __STEPPER_H
#define __STEPPER_H

#include <stdint.h>

/* 3200 脉冲 = 电机转 1 圈（TB6600 16 细分）。 */
#define STEPPER_PULSES_PER_REV  3200

/* 软件限幅：最高 10kHz 脉冲，对应 42 电机约 3.1 圈/s。 */
#define STEPPER_MAX_FREQ_HZ     10000

/* 初始化：停 TIM1、STEP/DIR 拉低、驱动器失能。 */
void Stepper_Init(void);

/* 使能/失能 TB6600；整合版 EN 硬接常使能时为无操作。
 * 保留接口，方便以后改回软件 EN。 */
void Stepper_Enable(uint8_t enable);

/* 走指定脉冲数，非阻塞。
 * steps > 0：正方向；steps < 0：反方向；单位是脉冲，不是圈。
 * freq_hz：脉冲频率（脉冲/s），代码会限幅到 100–10000。 */
void Stepper_MoveSteps(int32_t steps, uint16_t freq_hz);

/* 按圈数走：内部换算 rev * 3200，非阻塞。 */
void Stepper_MoveRevolutions(float rev, uint16_t freq_hz);

/* 连续转：dir > 0 正转，dir < 0 反转，直到 Stepper_Stop()。
 * 适合点动/手动升降，必须配合限位开关使用。 */
void Stepper_MoveContinuous(int8_t dir, uint16_t freq_hz);

/* 立即停脉冲，STEP 拉低；位置计数保留。 */
void Stepper_Stop(void);

/* 运行中改速度：只改 TIM1 的 ARR，下一个周期生效。 */
void Stepper_SetSpeed(uint16_t freq_hz);

/* 1 = 还在走；0 = 已停。 */
uint8_t Stepper_IsBusy(void);

/* 当前方向：+1 正转，-1 反转，0 已停。 */
int8_t Stepper_GetDirection(void);

/* 累计位置，单位脉冲，带方向符号。 */
int32_t Stepper_GetPosition(void);

/* TIM1 更新中断的实际处理函数。
 * 如果工程里已有 HAL_TIM_PeriodElapsedCallback，
 * 把 stepper.c 的 STEPPER_OWN_TIM_CALLBACK 改成 0，
 * 然后在现有回调里调用本函数。 */
void Stepper_TIM1_IRQHandler(void);

#endif
