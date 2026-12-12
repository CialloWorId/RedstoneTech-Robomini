#ifndef __ENCODER_H
#define __ENCODER_H

#include <stdint.h>

typedef enum
{
    ENC_FL = 0,   /* TIM2, PA0/PA1, 4x */
    ENC_FR,       /* TIM4, PB6/PB7, 4x */
    ENC_RL,       /* EXTI PA4, B=PA5, 2x */
    ENC_RR,       /* EXTI PA8, B=PA11, 2x */
    ENC_COUNT
} EncoderId;

void    Encoder_Init(void);
void    Encoder_Update(void);          /* call every 10 ms */
int32_t Encoder_GetTotal(EncoderId id);
float   Encoder_GetSpeed(EncoderId id); /* mm/s, 100 ms window */

#endif
