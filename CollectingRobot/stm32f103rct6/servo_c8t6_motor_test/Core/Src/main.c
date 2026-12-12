/* 4-channel motor PWM test for STM32F103C8T6
 * Sequence: each motor 30/60/100% forward, stop, 30/100% reverse, stop,
 * then all four 50% forward / reverse / stop, repeat.
 * USART1 115200: progress log.  PC13 LED toggles per motor.
 */

#include "main.h"
#include "gpio.h"
#include "tim.h"
#include "usart.h"
#include <stdio.h>

typedef struct {
  GPIO_TypeDef *port1;
  uint16_t pin1;
  GPIO_TypeDef *port2;
  uint16_t pin2;
  uint32_t channel;
} MotorCfg_t;

/* FL / FR / RL / RR, same pin plan as the 02 firmware */
static const MotorCfg_t k_motor[4] = {
  {GPIOB, GPIO_PIN_12, GPIOB, GPIO_PIN_13, TIM_CHANNEL_1}, /* FL PWM PA6 */
  {GPIOB, GPIO_PIN_14, GPIOB, GPIO_PIN_15, TIM_CHANNEL_2}, /* FR PWM PA7 */
  {GPIOB, GPIO_PIN_3,  GPIOB, GPIO_PIN_4,  TIM_CHANNEL_3}, /* RL PWM PB0 */
  {GPIOB, GPIO_PIN_5,  GPIOB, GPIO_PIN_2,  TIM_CHANNEL_4}, /* RR PWM PB1 */
};

#define PWM_ARR 3599U

void SystemClock_Config(void);
void Error_Handler(void);

int fputc(int ch, FILE *f)
{
  (void)f;
  while ((USART1->SR & USART_SR_TXE) == 0U)
  {
  }
  USART1->DR = (uint8_t)ch;
  return ch;
}

static void Motor_Set(int id, float s)
{
  const MotorCfg_t *m = &k_motor[id];
  float a = (s < 0.0f) ? -s : s;
  uint32_t pulse;

  if (a > 1.0f)
  {
    a = 1.0f;
  }
  pulse = (uint32_t)(a * (float)PWM_ARR);

  if (s > 0.01f)
  {
    HAL_GPIO_WritePin(m->port1, m->pin1, GPIO_PIN_SET);
    HAL_GPIO_WritePin(m->port2, m->pin2, GPIO_PIN_RESET);
  }
  else if (s < -0.01f)
  {
    HAL_GPIO_WritePin(m->port1, m->pin1, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(m->port2, m->pin2, GPIO_PIN_SET);
  }
  else
  {
    HAL_GPIO_WritePin(m->port1, m->pin1, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(m->port2, m->pin2, GPIO_PIN_RESET);
    pulse = 0U;
  }

  __HAL_TIM_SET_COMPARE(&htim3, m->channel, pulse);
}

static void All_Set(float s)
{
  int i;
  for (i = 0; i < 4; i++)
  {
    Motor_Set(i, s);
  }
}

int main(void)
{
  int i;

  HAL_Init();
  SystemClock_Config();
  MX_GPIO_Init();
  MX_USART1_UART_Init();
  MX_TIM3_Init();

  /* this test does not use the encoders */
  HAL_NVIC_DisableIRQ(EXTI4_IRQn);
  HAL_NVIC_DisableIRQ(EXTI9_5_IRQn);

  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2);
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_3);
  HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_4);
  All_Set(0.0f);

  printf("\r\nMOTOR TEST 4ch PWM + DIR\r\n");
  printf("FL PA6/PB12/PB13  FR PA7/PB14/PB15\r\n");
  printf("RL PB0/PB3/PB4    RR PB1/PB5/PB2\r\n");

  while (1)
  {
    for (i = 0; i < 4; i++)
    {
      printf("M%d forward 30%%\r\n", i + 1);
      Motor_Set(i, 0.3f);
      HAL_Delay(800);

      printf("M%d forward 60%%\r\n", i + 1);
      Motor_Set(i, 0.6f);
      HAL_Delay(800);

      printf("M%d forward 100%%\r\n", i + 1);
      Motor_Set(i, 1.0f);
      HAL_Delay(800);

      printf("M%d stop\r\n", i + 1);
      Motor_Set(i, 0.0f);
      HAL_Delay(400);

      printf("M%d reverse 30%%\r\n", i + 1);
      Motor_Set(i, -0.3f);
      HAL_Delay(800);

      printf("M%d reverse 100%%\r\n", i + 1);
      Motor_Set(i, -1.0f);
      HAL_Delay(800);

      printf("M%d stop\r\n", i + 1);
      Motor_Set(i, 0.0f);
      HAL_Delay(400);

      HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
    }

    printf("ALL forward 50%%\r\n");
    All_Set(0.5f);
    HAL_Delay(2000);

    printf("ALL reverse 50%%\r\n");
    All_Set(-0.5f);
    HAL_Delay(2000);

    printf("ALL stop\r\n");
    All_Set(0.0f);
    HAL_Delay(1000);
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
