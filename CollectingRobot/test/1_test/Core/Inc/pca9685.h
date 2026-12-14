/**
  ******************************************************************************
  * @file    pca9685.h
  * @brief   PCA9685 16 路 PWM 驱动接口（舵机控制）
  *
  * 使用顺序：
  *   PCA9685_Init(50.0f);
  *   PCA9685_SetPulseRange(ch, 550, 2450);
  *   PCA9685_SetAngle(ch, 90.0f);
  ******************************************************************************
  */
#ifndef __PCA9685_H
#define __PCA9685_H

#include <stdint.h>

void    PCA9685_SetAddress(uint8_t addr7);   /* 默认 0x40 */
uint8_t PCA9685_Probe(uint8_t addr7);        /* 1 = ACK */
uint8_t PCA9685_Init(float freq_hz);         /* 0 = OK */

void PCA9685_SetPWM(uint8_t ch, uint16_t on, uint16_t off);
void PCA9685_SetPulseRange(uint8_t ch, uint16_t min_us, uint16_t max_us);
void PCA9685_SetAngle(uint8_t ch, float angle_deg);   /* 0..180 */
void PCA9685_AllOff(void);

#endif
