#include "ibus.h"
#include "main.h"

static uint8_t  s_buf[IBUS_FRAME_LEN];
static uint8_t  s_idx;
static IBusData s_data;

void IBus_RxByte(uint8_t b)
{
    uint16_t sum;
    uint16_t chk;
    uint8_t  i;

    if (s_idx == 0 && b != 0x20)
    {
        return;
    }

    s_buf[s_idx++] = b;

    if (s_idx == 2 && s_buf[1] != 0x40)
    {
        s_idx = 0;
        return;
    }

    if (s_idx < IBUS_FRAME_LEN)
    {
        return;
    }

    s_idx = 0;

    sum = 0;
    for (i = 0; i < 30; i++)
    {
        sum += s_buf[i];
    }
    chk = (uint16_t)(0xFFFF - sum);

    if (s_buf[30] != (uint8_t)(chk & 0xFF) || s_buf[31] != (uint8_t)(chk >> 8))
    {
        return;
    }

    for (i = 0; i < IBUS_CHANNELS; i++)
    {
        s_data.ch[i] = (uint16_t)(s_buf[2 + 2 * i] | (s_buf[3 + 2 * i] << 8));
    }
    s_data.last_tick = HAL_GetTick();
    s_data.valid = 1;
}

uint8_t IBus_IsAlive(void)
{
    if (!s_data.valid)
    {
        return 0;
    }
    return (HAL_GetTick() - s_data.last_tick <= IBUS_TIMEOUT_MS) ? 1 : 0;
}

uint8_t IBus_Get(IBusData *out)
{
    if (!IBus_IsAlive() || out == 0)
    {
        return 0;
    }
    *out = s_data;
    return 1;
}
