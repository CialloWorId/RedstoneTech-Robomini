/**
  ******************************************************************************
  * @file    motor4ch.h
  * @brief   松甲科技 四路编码器电机驱动模块（UART 115200）驱动
  *
  * 接线（主控 USART3）：
  *   PB10 (USART3_TX) -> 模块 UART 接口 RX
  *   PB11 (USART3_RX) <- 模块 UART 接口 TX
  *   GND              <-> 模块 UART 接口 GND（模块 UART 的 5V 脚不接）
  *   模块电源 KF126-5.0-2P 接 12V，拨动开关控制通断
  *
  * 电机口：A=左前  B=右前  C=左后  D=右后
  * 模块默认 AB、CD 反向，四个口都给正速度时正好整辆车向前
  *
  * 下发模式在 motor4ch.c 顶部选：
  *   MOTOR4CH_USE_OPENLOOP = 1  开环 $Car_Pwm（不依赖编码器，保底用）
  *   MOTOR4CH_USE_OPENLOOP = 0  闭环 $Car（单位 m/s，编码器正常时用）
  ******************************************************************************
  */
#ifndef __MOTOR4CH_H
#define __MOTOR4CH_H

#include <stdint.h>

/* 模块初始化：启动 USART3 接收，下发 电机类型=520、编码器极性、轮径/线数/减速比 */
void Motor4Ch_Init(void);

/* 每 50ms 调一次：麦轮逆运动学，算四轮速度并下发
   vx 向前，vy 向左平移，w 逆时针自转，范围都是 -1 ~ +1 */
void Motor4Ch_SetVelocity(float vx, float vy, float w);

/* 主循环每次调：把 USART3 收到的回包解析完（编码器计数等） */
void Motor4Ch_Poll(void);

/* 请求一次 20ms 编码器计数：$MOTOR_4CH_READ:encoder_20ms!（约 100ms 调一次） */
void Motor4Ch_RequestEncoder(void);

/* 最近一次回包里的 20ms 脉冲计数，i = 0~3 对应 A~D */
int16_t Motor4Ch_GetPulse(uint8_t i);

/* 换算后的轮速，单位 m/s，i = 0~3 对应 A~D */
float Motor4Ch_GetSpeed(uint8_t i);

/* 1 = 最近 500ms 内收到过有效回包（模块在线） */
uint8_t Motor4Ch_IsOnline(void);

/* 给 mc_protocol.c 的 HAL_UART 回调转发用 */
void Motor4Ch_RxCplt(void);
void Motor4Ch_ErrorIrq(void);

#endif
