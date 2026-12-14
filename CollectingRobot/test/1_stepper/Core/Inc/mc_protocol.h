/**
  ******************************************************************************
  * @file    mc_protocol.h
  * @brief   mc 协议解析（帧头 "mc"，不定长，以 \n 或 # 结尾）
  *
  * 帧格式（ASCII，逗号分隔，参数个数按命令定）：
  *   mcS,90,90,90,90\n        四个舵机角度 0~180
  *   mcC,0.5,0,-0.3,90\n      vx,vy,w(-1~1) + 舵机0角度
  ******************************************************************************
  */
#ifndef __MC_PROTOCOL_H
#define __MC_PROTOCOL_H

#include <stdint.h>

typedef struct
{
    uint8_t servo_valid;     /* 本次收到 S 帧 */
    uint8_t chassis_valid;   /* 本次收到 C 帧 */
    uint8_t move_valid;      /* 本次收到 T 帧（调序列速度） */
    uint8_t joy_valid;       /* 本次收到 J 帧（摇杆） */
    uint8_t key_valid;       /* 本次收到 K 帧（追加关键帧） */
    uint8_t clear_valid;     /* 本次收到 Q 帧（清空队列） */
    uint8_t z_valid;         /* 本次收到 Z 帧（步进角度） */
    int     servo[4];        /* S 帧：四个角度 0~180 */
    float   vx, vy, w;       /* C 帧：-1.0 ~ +1.0 */
    int     servo0;          /* C 帧：舵机0角度 0~180 */
    uint16_t move_ms;        /* T 帧：每段过渡时长 ms，0 = 用关键帧表默认 */
    int     axis[4];         /* J 帧：四轴摇杆 -100 ~ +100 */
    uint16_t key_move;       /* K 帧：本段过渡时长 ms */
    uint16_t key_hold;       /* K 帧：到位停留 ms */
    int     key_a[4];        /* K 帧：四个角度 0~180 */
    float   z_deg;           /* Z 帧：步进相对角度（+/-） */
    uint16_t z_rpm;          /* Z 帧：步进转速 1~200 */
} McCmd;

/* 启动 USART1/USART2 单字节中断接收（USART1 调试口，USART2 接 ESP32） */
void Mc_Init(void);

/* 主循环轮询：返回 1 = 收到新命令（写入 *out），0 = 没收到 */
int Mc_Poll(McCmd *out);

/* 主动往命令来源串口发一行（如队列播完回 "DONE\r\n"） */
void Mc_SendLine(const char *s);

#endif
