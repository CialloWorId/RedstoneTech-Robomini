#ifndef __MOTOR_H
#define __MOTOR_H

#include <stdint.h>

typedef enum
{
    MOTOR_FL = 0,
    MOTOR_FR,
    MOTOR_RL,
    MOTOR_RR,
    MOTOR_COUNT
} MotorId;

void Motor_Init(void);
void Motor_Set(MotorId id, float cmd);   /* -1.0 .. +1.0 */
void Motor_StopAll(void);

#endif
