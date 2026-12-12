/* Mecha Cup 2027 afternoon test firmware
 * 4x JGB37-520 (PWM + IN1/IN2), 4x MG996R on PCA9685, ESP32 on USART2
 *
 * Target : STM32F103C8T6, HAL, 72 MHz HSE
 * CubeMX : PC13 LED, I2C1 PB8/PB9, USART1 PA9/PA10 (USB-TTL),
 *          USART2 PA2/PA3 (ESP32), TIM3 CH1-4 PWM 20 kHz,
 *          TIM2 PA0/PA1 encoder, TIM4 PB6/PB7 encoder
 */

#include "main.h"
#include "i2c.h"
#include "usart.h"
#include "gpio.h"
#include "tim.h"
#include "protocol.h"
#include "pca9685.h"
#include "motor.h"
#include "encoder.h"
#include "ibus.h"
#include "stepper.h"
#include <stdio.h>

#define LED_PORT        GPIOC
#define LED_PIN         GPIO_PIN_13

/* 限位开关：一端接 GND，一端接引脚；GPIO 内部上拉，低电平=触发。
 * 整合版把 PC14/PC15 从步进 EN 腾出来给上下限位。 */
#define LIMIT_UP_PORT   GPIOC
#define LIMIT_UP_PIN    GPIO_PIN_14
#define LIMIT_DOWN_PORT GPIOC
#define LIMIT_DOWN_PIN  GPIO_PIN_15
#define LIMIT_ACTIVE_LOW 1

#define CMD_TIMEOUT_MS  500     /* ESP32 keepalive timeout */
#define CMD_TIMEOUT_USB 2000    /* USB-TTL single-frame hold time */
#define ACCEL_STEP      0.05f    /* per 10 ms, 0 -> full scale in 200 ms */
#define SERVO_STEP      3.0f     /* deg per 20 ms */
#define SERVO_SELF_TEST 1

static const uint8_t k_servo_ch[4] = {0, 1, 2, 3};

/* Per-servo calibration: narrow these if a servo buzzes at 0 or 180 deg. */
static const uint16_t k_servo_min_us[4] = {550, 550, 550, 550};
static const uint16_t k_servo_max_us[4] = {2450, 2450, 2450, 2450};

static uint8_t s_pca_ok = 0;
static float   s_servo_now[4]    = {90.0f, 90.0f, 90.0f, 90.0f};
static float   s_servo_target[4] = {90.0f, 90.0f, 90.0f, 90.0f};
static float   s_motor_now[4]    = {0.0f, 0.0f, 0.0f, 0.0f};

static float    s_vx = 0.0f;
static float    s_vy = 0.0f;
static float    s_w  = 0.0f;
static uint32_t s_last_move = 0;
static uint8_t  s_last_src = PROTO_SRC_USART1;
static uint8_t  s_rc_active = 0;
static uint8_t  s_estop = 0;    /* 1 = 软件急停锁存，$R# 解除 */

void SystemClock_Config(void);
void Error_Handler(void);

static float absf(float v)
{
    return (v < 0.0f) ? -v : v;
}

static float clampf(float v, float lo, float hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

static float rc_axis(uint16_t v)
{
    int32_t d = (int32_t)v - 1500;
    if (d > -30 && d < 30)
    {
        d = 0;
    }
    return clampf((float)d / 500.0f, -1.0f, 1.0f);
}

static float rc_servo_angle(uint16_t v)
{
    return clampf(((float)v - 1000.0f) * 0.18f, 0.0f, 180.0f);
}

/* 读限位：开关按下把引脚拉低。 */
static uint8_t limit_active(GPIO_TypeDef *port, uint16_t pin)
{
#if LIMIT_ACTIVE_LOW
    return (HAL_GPIO_ReadPin(port, pin) == GPIO_PIN_RESET) ? 1 : 0;
#else
    return (HAL_GPIO_ReadPin(port, pin) == GPIO_PIN_SET) ? 1 : 0;
#endif
}

static uint8_t limit_up_active(void)
{
    return limit_active(LIMIT_UP_PORT, LIMIT_UP_PIN);
}

static uint8_t limit_down_active(void)
{
    return limit_active(LIMIT_DOWN_PORT, LIMIT_DOWN_PIN);
}

/* Direct DR write avoids the HAL TX lock blocking UART RX re-arm. */
static void uart1_putc(uint8_t c)
{
    while ((USART1->SR & USART_SR_TXE) == 0U)
    {
    }
    USART1->DR = c;
}

#if defined(__GNUC__)
int __io_putchar(int ch)
{
    uart1_putc((uint8_t)ch);
    return ch;
}
#endif

int fputc(int ch, FILE *f)
{
    (void)f;
    uart1_putc((uint8_t)ch);
    return ch;
}

static uint8_t ScanBus(void)
{
    uint8_t addr;
    uint8_t first = 0;

    printf("I2C scan 0x40-0x7F:\r\n");
    for (addr = 0x40; addr <= 0x7F; addr++)
    {
        if (PCA9685_Probe(addr))
        {
            printf("  found 0x%02X\r\n", addr);
            if (first == 0)
            {
                first = addr;
            }
        }
    }

    if (first == 0)
    {
        printf("  none. Check 3V3/GND/SCL/SDA, 4.7k pull-up, A5-OE cut, A5->GND\r\n");
    }
    return first;
}

static void ServoSelfTest(void)
{
    int a;
    uint8_t i;

    printf("servo self-test CH2/3/6/7 (one by one)\r\n");

    for (i = 0; i < 4; i++)
    {
        printf("  CH%d\r\n", k_servo_ch[i]);

        for (a = 90; a >= 0; a -= 15)
        {
            PCA9685_SetAngle(k_servo_ch[i], (float)a);
            HAL_Delay(100);
        }
        for (a = 0; a <= 180; a += 15)
        {
            PCA9685_SetAngle(k_servo_ch[i], (float)a);
            HAL_Delay(100);
        }
        for (a = 180; a >= 90; a -= 15)
        {
            PCA9685_SetAngle(k_servo_ch[i], (float)a);
            HAL_Delay(100);
        }
        PCA9685_SetAngle(k_servo_ch[i], 90.0f);
        HAL_Delay(200);
    }

    printf("self-test done\r\n");
}

static void ChassisTask(void)
{
    float fl = s_vx - s_vy - s_w;
    float fr = s_vx + s_vy + s_w;
    float rl = s_vx + s_vy - s_w;
    float rr = s_vx - s_vy + s_w;
    float maxv = 1.0f;
    float target[4];
    int i;

    if (absf(fl) > maxv) maxv = absf(fl);
    if (absf(fr) > maxv) maxv = absf(fr);
    if (absf(rl) > maxv) maxv = absf(rl);
    if (absf(rr) > maxv) maxv = absf(rr);

    target[0] = fl / maxv;
    target[1] = fr / maxv;
    target[2] = rl / maxv;
    target[3] = rr / maxv;

    for (i = 0; i < 4; i++)
    {
        float d = target[i] - s_motor_now[i];

        if (d > ACCEL_STEP)  d = ACCEL_STEP;
        if (d < -ACCEL_STEP) d = -ACCEL_STEP;

        s_motor_now[i] += d;
        Motor_Set((MotorId)i, s_motor_now[i]);
    }
}

static void ServoTask(void)
{
    uint8_t i;

    for (i = 0; i < 4; i++)
    {
        float d = s_servo_target[i] - s_servo_now[i];

        if (d > SERVO_STEP)  d = SERVO_STEP;
        if (d < -SERVO_STEP) d = -SERVO_STEP;

        s_servo_now[i] += d;

        if (s_pca_ok)
        {
            PCA9685_SetAngle(k_servo_ch[i], s_servo_now[i]);
        }
    }
}

int main(void)
{
    uint32_t t_led = 0;
    uint32_t t_10 = 0;
    uint32_t t_20 = 0;
    uint32_t t_rc = 0;
    uint8_t pca_addr;
    Cmd_t cmd;
    IBusData rc;
    int r;
    int i;

    HAL_Init();
    SystemClock_Config();
    MX_GPIO_Init();
    MX_I2C1_Init();
    MX_USART1_UART_Init();
    MX_USART2_UART_Init();
    MX_USART3_UART_Init();
    MX_TIM2_Init();
    MX_TIM3_Init();
    MX_TIM4_Init();
    MX_TIM1_Init();     /* stepper time base */

    HAL_GPIO_WritePin(LED_PORT, LED_PIN, GPIO_PIN_SET);

    printf("\r\nBOOT afternoon: 4 motors + 4 servos + stepper\r\n");
    printf("$C,vx,vy,w,servo#   chassis + CH2\r\n");
    printf("$S,a2,a3,a6,a7#     four servos\r\n");
    printf("$U,<steps>,<freq>#  stepper up\r\n");
    printf("$D,<steps>,<freq>#  stepper down, $H# stop, $P# position\r\n");
    printf("$Z# e-stop latch, $R# reset; limits PC14/PC15 active-low\r\n");
    printf("RC: iBUS on PB11, CH6 high = receiver drive\r\n");

    Protocol_Init();
    Motor_Init();
    Encoder_Init();
    Stepper_Init();
    Stepper_Enable(1);      /* hold the lift; use $H# to stop pulses */

    pca_addr = ScanBus();
    if (pca_addr != 0)
    {
        PCA9685_SetAddress(pca_addr);
        if (PCA9685_Init(50.0f) == 0)
        {
            s_pca_ok = 1;

            for (i = 0; i < 4; i++)
            {
                PCA9685_SetPulseRange(k_servo_ch[i],
                                      k_servo_min_us[i],
                                      k_servo_max_us[i]);
            }

            printf("PCA9685 init OK, 50Hz, servo 550-2450us\r\n");
#if SERVO_SELF_TEST
            ServoSelfTest();
#endif
        }
        else
        {
            printf("PCA9685 init FAIL\r\n");
        }
    }

    while (1)
    {
        uint32_t now = HAL_GetTick();

        if (now - t_led >= 500)
        {
            t_led = now;
            HAL_GPIO_TogglePin(LED_PORT, LED_PIN);
        }

        r = Protocol_Poll(&cmd);
        if (r == 1)
        {
            if (cmd.type == CMD_ESTOP)
            {
                if (cmd.step_cmd == 'Z')
                {
                    s_estop = 1;
                    s_vx = 0.0f;
                    s_vy = 0.0f;
                    s_w  = 0.0f;
                    s_rc_active = 0;
                    Motor_StopAll();
                    Stepper_Stop();

                    for (i = 0; i < 4; i++)
                    {
                        s_motor_now[i] = 0.0f;
                    }

                    if (cmd.src == PROTO_SRC_USART1)
                    {
                        printf("ESTOP\r\n");
                    }
                }
                else if (cmd.step_cmd == 'R')
                {
                    s_estop = 0;

                    if (cmd.src == PROTO_SRC_USART1)
                    {
                        printf("READY\r\n");
                    }
                }
            }
            else if (s_estop &&
                     !(cmd.type == CMD_STEPPER &&
                       (cmd.step_cmd == 'H' || cmd.step_cmd == 'P')))
            {
                /* 急停锁存期间只允许 $H / $P / $R，其他运动命令拒绝。 */
                if (cmd.src == PROTO_SRC_USART1)
                {
                    printf("ERR ESTOP\r\n");
                }
            }
            else if (cmd.type == CMD_CHASSIS)
            {
                s_vx = cmd.vx;
                s_vy = cmd.vy;
                s_w  = cmd.w;
                s_servo_target[0] = (float)cmd.servo;
                s_last_move = now;
                s_last_src = cmd.src;

                if (cmd.src == PROTO_SRC_USART1)
                {
                    printf("OK C vx=%d vy=%d w=%d servo=%d\r\n",
                           (int)(cmd.vx * 100.0f),
                           (int)(cmd.vy * 100.0f),
                           (int)(cmd.w * 100.0f),
                           cmd.servo);
                }
            }
            else if (cmd.type == CMD_SERVO)
            {
                for (i = 0; i < 4; i++)
                {
                    s_servo_target[i] = (float)cmd.s[i];
                }

                if (cmd.src == PROTO_SRC_USART1)
                {
                    printf("OK S %d,%d,%d,%d\r\n",
                           cmd.s[0], cmd.s[1], cmd.s[2], cmd.s[3]);
                }
            }
            else if (cmd.type == CMD_STEPPER)
            {
                uint8_t step_ok = 1;

                if (cmd.step_cmd == 'U')
                {
                    if (limit_up_active())
                    {
                        step_ok = 0;
                        if (cmd.src == PROTO_SRC_USART1)
                        {
                            printf("ERR LIMIT UP\r\n");
                        }
                    }
                    else
                    {
                        Stepper_MoveSteps(cmd.step_steps, (uint16_t)cmd.step_freq);
                    }
                }
                else if (cmd.step_cmd == 'D')
                {
                    if (limit_down_active())
                    {
                        step_ok = 0;
                        if (cmd.src == PROTO_SRC_USART1)
                        {
                            printf("ERR LIMIT DOWN\r\n");
                        }
                    }
                    else
                    {
                        Stepper_MoveSteps(-cmd.step_steps, (uint16_t)cmd.step_freq);
                    }
                }
                else if (cmd.step_cmd == 'H')
                {
                    Stepper_Stop();
                }
                else if (cmd.step_cmd == 'P')
                {
                    if (cmd.src == PROTO_SRC_USART1)
                    {
                        printf("POS,%ld\r\n", (long)Stepper_GetPosition());
                    }
                }

                if (step_ok && cmd.step_cmd != 'P' && cmd.src == PROTO_SRC_USART1)
                {
                    printf("OK %c\r\n", cmd.step_cmd);
                }
            }
        }
        else if (r < 0)
        {
            if (cmd.src == PROTO_SRC_USART1)
            {
                printf("ERR\r\n");
            }
        }

        if (now - t_10 >= 10)
        {
            t_10 = now;

            if (!s_estop && IBus_Get(&rc) && rc.ch[5] > 1500)
            {
                s_vx = rc_axis(rc.ch[1]);
                s_vy = rc_axis(rc.ch[0]);
                s_w  = rc_axis(rc.ch[3]);
                s_servo_target[0] = rc_servo_angle(rc.ch[4]);
                s_rc_active = 1;
            }
            else
            {
                if (s_rc_active)
                {
                    s_vx = 0.0f;
                    s_vy = 0.0f;
                    s_w  = 0.0f;
                }
                s_rc_active = 0;
            }

            if (s_estop)
            {
                s_vx = 0.0f;
                s_vy = 0.0f;
                s_w  = 0.0f;
            }

            if (!s_estop && !s_rc_active &&
                (now - s_last_move >
                 ((s_last_src == PROTO_SRC_USART1) ? CMD_TIMEOUT_USB : CMD_TIMEOUT_MS)))
            {
                s_vx = 0.0f;
                s_vy = 0.0f;
                s_w  = 0.0f;
            }

            /* 步进运行中撞限位：按当前方向立即停脉冲。 */
            if (Stepper_IsBusy())
            {
                int8_t step_dir = Stepper_GetDirection();

                if ((step_dir > 0 && limit_up_active()) ||
                    (step_dir < 0 && limit_down_active()))
                {
                    Stepper_Stop();
                }
            }

            ChassisTask();
            Encoder_Update();
        }

        if (now - t_20 >= 20)
        {
            t_20 = now;
            ServoTask();
        }

        if (now - t_rc >= 1000)
        {
            t_rc = now;

            if (IBus_Get(&rc))
            {
                printf("RC %d %d %d %d %d %d%s\r\n",
                       rc.ch[0], rc.ch[1], rc.ch[2], rc.ch[3], rc.ch[4], rc.ch[5],
                       (rc.ch[5] > 1500) ? " ARM" : "");
            }
            else
            {
                printf("RC ---\r\n");
            }

            printf("SPD FL=%d FR=%d RL=%d RR=%d mm/s | ENC %ld %ld %ld %ld\r\n",
                   (int)Encoder_GetSpeed(ENC_FL),
                   (int)Encoder_GetSpeed(ENC_FR),
                   (int)Encoder_GetSpeed(ENC_RL),
                   (int)Encoder_GetSpeed(ENC_RR),
                   (long)Encoder_GetTotal(ENC_FL),
                   (long)Encoder_GetTotal(ENC_FR),
                   (long)Encoder_GetTotal(ENC_RL),
                   (long)Encoder_GetTotal(ENC_RR));
        }
    }
}

void SystemClock_Config(void)
{
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

    RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    RCC_OscInitStruct.HSEState = RCC_HSE_ON;
    RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
    RCC_OscInitStruct.HSIState = RCC_HSI_ON;
    RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
    RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
    {
        Error_Handler();
    }

    RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK
                                | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
    RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;
    if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
    {
        Error_Handler();
    }
}

void Error_Handler(void)
{
    __disable_irq();
    while (1)
    {
    }
}
