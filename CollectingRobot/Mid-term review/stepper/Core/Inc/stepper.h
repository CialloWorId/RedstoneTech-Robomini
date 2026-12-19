/**
  ******************************************************************************
  * @file    stepper.h
  * @brief   42 步进电机（TB6600）角度控制接口
  *
  * 接线（共阳法）：
  *   TB6600 PUL+ / DIR+ / ENA+  -> +5V
  *   TB6600 PUL-                -> PB13（STEP，TIM1 中断翻转）
  *   TB6600 DIR-                -> PB14（方向，高=正转）
  *   TB6600 ENA-                -> GND（常使能）
  *   TB6600 VCC/GND             -> 12V / 电源地（与主控共地）
  *
  * 细分：16 -> 200*16 = 3200 脉冲/圈
  * 角度换算：steps = deg * 3200 / 360
  ******************************************************************************
  */
#ifndef __STEPPER_H
#define __STEPPER_H

#include <stdint.h>

#define STEP_PER_REV  3200      /* 16 细分：200*16 */

/* 初始化 TIM1(1MHz 更新中断) + PB13/PB14 GPIO */
void Step_Init(void);

/* 相对移动：deg 带符号（+正转/-反转），rpm 转速（1~200） */
void Step_MoveAngle(float deg, uint16_t rpm);

/* 立即停止（当前脉冲发完为止） */
void Step_Stop(void);

/* 累计位置（步），上电清零 */
int32_t Step_GetPos(void);
void    Step_Zero(void);

/* 1 = 正在走 */
uint8_t Step_IsBusy(void);

/* 取"移动完成"事件（主循环里轮询，返回 1 时发 DONE） */
uint8_t Step_TakeDone(void);

#endif
