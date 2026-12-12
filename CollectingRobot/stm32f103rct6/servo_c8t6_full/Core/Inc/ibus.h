#ifndef __IBUS_H
#define __IBUS_H

#include <stdint.h>

#define IBUS_CHANNELS   14
#define IBUS_FRAME_LEN  32
#define IBUS_TIMEOUT_MS 500

typedef struct
{
    uint16_t ch[IBUS_CHANNELS];
    uint32_t last_tick;
    uint8_t  valid;
} IBusData;

void    IBus_RxByte(uint8_t b);
uint8_t IBus_Get(IBusData *out);   /* 1 = valid and fresh */
uint8_t IBus_IsAlive(void);

#endif
