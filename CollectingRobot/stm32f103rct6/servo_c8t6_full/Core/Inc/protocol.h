#ifndef __PROTOCOL_H
#define __PROTOCOL_H

#include <stdint.h>

#define PROTO_SRC_USART1  1   /* USB-TTL debug */
#define PROTO_SRC_USART2  2   /* ESP32 */

typedef enum
{
    CMD_NONE = 0,
    CMD_CHASSIS,   /* $C,vx,vy,w,servo#        */
    CMD_SERVO,     /* $S,a2,a3,a6,a7#          */
    CMD_STEPPER,   /* $U/$D,<steps>,<freq>#、$H#、$P# */
    CMD_ESTOP      /* $Z# 急停锁存、$R# 解除 */
} CmdType;

typedef struct
{
    CmdType type;
    uint8_t src;
    float   vx;
    float   vy;
    float   w;
    int     servo;     /* CMD_CHASSIS: CH2 angle */
    int     s[4];      /* CMD_SERVO: CH2,CH3,CH6,CH7 */

    uint8_t step_cmd;  /* 'U' / 'D' / 'H' / 'P' */
    int32_t step_steps;
    int     step_freq; /* pulses/s, 100..10000 */
} Cmd_t;

void Protocol_Init(void);
void Protocol_RxByte(uint8_t src, uint8_t b);

/* 1 = valid frame, -1 = invalid/timeout, 0 = no complete frame yet */
int Protocol_Poll(Cmd_t *out);

#endif
