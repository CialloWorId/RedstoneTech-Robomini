#include "pca9685.h"
#include "i2c.h"
#include "main.h"

#define REG_MODE1       0x00
#define REG_MODE2       0x01
#define REG_PRESCALE    0xFE
#define REG_LED0_ON_L   0x06

#define PCA9685_OSC_HZ  25000000.0f

static uint8_t s_addr = 0x40;

/* Per-channel endpoint calibration: narrow these if a servo buzzes at 0/180. */
static uint16_t s_min_us[16] =
{
    500, 500, 500, 500, 500, 500, 500, 500,
    500, 500, 500, 500, 500, 500, 500, 500
};
static uint16_t s_max_us[16] =
{
    2500, 2500, 2500, 2500, 2500, 2500, 2500, 2500,
    2500, 2500, 2500, 2500, 2500, 2500, 2500, 2500
};

static uint8_t wr8(uint8_t reg, uint8_t val)
{
    HAL_StatusTypeDef st;
    st = HAL_I2C_Mem_Write(&hi2c1, (uint16_t)(s_addr << 1), reg,
                           I2C_MEMADD_SIZE_8BIT, &val, 1, 20);
    return (st == HAL_OK) ? 0 : 1;
}

void PCA9685_SetAddress(uint8_t addr7)
{
    s_addr = addr7;
}

uint8_t PCA9685_Probe(uint8_t addr7)
{
    HAL_StatusTypeDef st;

    if (addr7 < 0x40 || addr7 > 0x7F)
    {
        return 0;
    }
    st = HAL_I2C_IsDeviceReady(&hi2c1, (uint16_t)(addr7 << 1), 2, 10);
    return (st == HAL_OK) ? 1 : 0;
}

uint8_t PCA9685_Init(float freq_hz)
{
    uint8_t prescale;
    float p;

    if (freq_hz < 24.0f)
    {
        freq_hz = 24.0f;
    }
    if (freq_hz > 1526.0f)
    {
        freq_hz = 1526.0f;
    }

    p = PCA9685_OSC_HZ / (4096.0f * freq_hz) - 1.0f + 0.5f;
    if (p < 3.0f)
    {
        p = 3.0f;
    }
    if (p > 255.0f)
    {
        p = 255.0f;
    }
    prescale = (uint8_t)p;

    if (!PCA9685_Probe(s_addr))
    {
        return 1;
    }

    if (wr8(REG_MODE1, 0x00))            /* normal mode   */
    {
        return 2;
    }
    if (wr8(REG_MODE1, 0x10))            /* sleep         */
    {
        return 3;
    }
    if (wr8(REG_PRESCALE, prescale))     /* 50Hz -> 121   */
    {
        return 4;
    }
    if (wr8(REG_MODE1, 0x00))            /* wake          */
    {
        return 5;
    }
    HAL_Delay(2);
    if (wr8(REG_MODE1, 0xA1))            /* restart+AI+allcall */
    {
        return 6;
    }
    if (wr8(REG_MODE2, 0x04))            /* totem-pole output  */
    {
        return 7;
    }

    PCA9685_AllOff();
    return 0;
}

void PCA9685_SetPWM(uint8_t ch, uint16_t on, uint16_t off)
{
    uint8_t buf[4];

    if (ch > 15)
    {
        return;
    }

    buf[0] = (uint8_t)(on & 0xFF);
    buf[1] = (uint8_t)(on >> 8);
    buf[2] = (uint8_t)(off & 0xFF);
    buf[3] = (uint8_t)(off >> 8);

    (void)HAL_I2C_Mem_Write(&hi2c1, (uint16_t)(s_addr << 1),
                            (uint8_t)(REG_LED0_ON_L + 4 * ch),
                            I2C_MEMADD_SIZE_8BIT, buf, 4, 20);
}

void PCA9685_SetPulseRange(uint8_t ch, uint16_t min_us, uint16_t max_us)
{
    if (ch > 15)
    {
        return;
    }
    if (min_us < 300)
    {
        min_us = 300;
    }
    if (max_us > 2700)
    {
        max_us = 2700;
    }
    if (max_us < min_us + 100)
    {
        max_us = min_us + 100;
    }
    s_min_us[ch] = min_us;
    s_max_us[ch] = max_us;
}

void PCA9685_SetAngle(uint8_t ch, float angle_deg)
{
    float pulse_us;
    uint16_t off;
    uint16_t lo;
    uint16_t hi;

    if (ch > 15)
    {
        return;
    }
    if (angle_deg < 0.0f)
    {
        angle_deg = 0.0f;
    }
    if (angle_deg > 180.0f)
    {
        angle_deg = 180.0f;
    }

    lo = s_min_us[ch];
    hi = s_max_us[ch];

    /* angle 0..180 -> lo..hi us, 50Hz period = 20000 us */
    pulse_us = (float)lo + angle_deg * ((float)(hi - lo) / 180.0f);
    off = (uint16_t)(pulse_us * 4096.0f / 20000.0f + 0.5f);

    PCA9685_SetPWM(ch, 0, off);
}

void PCA9685_AllOff(void)
{
    uint8_t ch;

    for (ch = 0; ch < 16; ch++)
    {
        PCA9685_SetPWM(ch, 0, 0);
    }
}
