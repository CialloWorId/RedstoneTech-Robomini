/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "i2c.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "pca9685.h"
#include "mc_protocol.h"
#include "stepper.h"
#include <string.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/* ================= 舵机控制 + mc 命令 ================= */

/* U4/U5/U8/U9 对应 PCA9685 CH0~CH3 */
static const uint8_t k_servo_ch[4] = {0, 1, 2, 3};

static float s_servo_now[4]    = {90.0f, 90.0f, 90.0f, 90.0f};
static float s_servo_target[4] = {90.0f, 90.0f, 90.0f, 90.0f};
static float s_servo_last[4]   = {90.0f, 90.0f, 90.0f, 90.0f};

static float s_vx = 0.0f, s_vy = 0.0f, s_w = 0.0f;
static uint32_t s_last_c_tick = 0;      /* 最近一次 C 帧时刻 */

static void uart_log(const char *s)
{
    HAL_UART_Transmit(&huart1, (uint8_t *)s, (uint16_t)strlen(s), 20);
}

/* 20ms：舵机平滑（每步最多 3 度，角度变了才写 I2C） */
static void ServoTask(void)
{
    uint8_t i;

    for (i = 0; i < 4; i++)
    {
        float d = s_servo_target[i] - s_servo_now[i];

        if (d >  3.0f) d =  3.0f;
        if (d < -3.0f) d = -3.0f;

        s_servo_now[i] += d;
        if (s_servo_now[i] != s_servo_last[i])
        {
            PCA9685_SetAngle(k_servo_ch[i], s_servo_now[i]);
            s_servo_last[i] = s_servo_now[i];
        }
    }
}

/* ===== 关键帧序列（方法 3，S 曲线版）：上电自动演示，收到 mcS 后交回手动 ===== */
typedef struct
{
    uint8_t  a[4];       /* 四个角度：CH0~CH3 */
    uint16_t move_ms;    /* 从上一帧过渡到本帧的时长（越大越慢） */
    uint16_t hold_ms;    /* 到位后停留时间 */
} KeyFrame;

static const KeyFrame k_demo[] =
{
    {{ 90,  90,  90,  90},    0, 300},   /* 起始帧，直接到位 */
    {{  0,  90,  90,  90},  800, 200},
    {{180,  90,  90,  90}, 1200, 200},
    {{ 90,   0,  90,  90},  800, 200},
    {{ 90, 180,  90,  90}, 1200, 200},
    {{ 90,  90,   0,  90},  800, 200},
    {{ 90,  90, 180,  90}, 1200, 200},
    {{ 90,  90,  90,   0},  800, 200},
    {{ 90,  90,  90, 180}, 1200, 200},
    {{  0, 180,   0, 180}, 1200, 500},
    {{ 90,  90,  90,  90}, 1000, 500}
};
#define DEMO_N  (sizeof(k_demo) / sizeof(k_demo[0]))

static uint8_t  s_seq_idx;          /* 当前目标帧号 */
static uint8_t  s_seq_on = 0;       /* 0=上电不自动演示（只跑步进时避免 I2C 超时拖慢） */
static uint32_t s_hold_until;       /* 停留截止时刻 */

static uint8_t  s_seg_active;       /* 1=正在做一段 S 曲线过渡 */
static uint8_t  s_seg_first = 1;    /* 第一帧直接到位，不做过渡 */
static uint32_t s_seg_t0;           /* 过渡起始时刻 */
static uint16_t s_seg_ms;           /* 过渡总时长 */
static float    s_seg_start[4];     /* 过渡起点角度 */

static uint16_t s_move_override;    /* 串口 mcT 调的速度：0=用表默认，否则覆盖 move_ms */

/* 五次多项式插值：s = 10u³ − 15u⁴ + 6u⁵
   起止点位置、速度、加速度全部为 0，比三次 S 曲线更平滑（无加速度突变）。
   峰值速度 = 平均速度的 1.875 倍，出现在 u=0.5 附近。
   每 20ms 算一次当前应处的位置，直接写 PCA9685；
   速度节奏由 move_ms（或串口 mcT 覆盖值）决定。 */
static void SeqTask(void)
{
    const KeyFrame *kf;
    uint8_t i;
    uint32_t now;
    float u, s;

    if (!s_seq_on)
    {
        return;
    }

    now = HAL_GetTick();
    if ((int32_t)(now - s_hold_until) < 0)   /* 停留中 */
    {
        return;
    }

    kf = &k_demo[s_seq_idx];

    if (!s_seg_active)                       /* 开始一段新过渡 */
    {
        for (i = 0; i < 4; i++)
        {
            s_seg_start[i] = s_servo_now[i];
        }
        if (s_seg_first)
        {
            s_seg_ms = 0;                    /* 第一帧直接到位 */
            s_seg_first = 0;
        }
        else
        {
            /* 串口 mcT 设了覆盖值就用它，否则用本帧表里的 move_ms */
            s_seg_ms = (s_move_override != 0) ? s_move_override : kf->move_ms;
        }
        s_seg_t0 = now;
        s_seg_active = 1;
    }

    if (s_seg_ms == 0)
    {
        u = 1.0f;
    }
    else
    {
        u = (float)(now - s_seg_t0) / (float)s_seg_ms;
        if (u > 1.0f)
        {
            u = 1.0f;
        }
    }

    /* 五次多项式位置系数：s = 10u³ − 15u⁴ + 6u⁵ = u³(10 − 15u + 6u²) */
    s = (u * u * u) * (10.0f - 15.0f * u + 6.0f * u * u);

    for (i = 0; i < 4; i++)
    {
        float pos = s_seg_start[i] + ((float)kf->a[i] - s_seg_start[i]) * s;

        s_servo_now[i] = pos;
        s_servo_target[i] = pos;             /* 和手动模式共用同一变量 */
        if (pos != s_servo_last[i])
        {
            PCA9685_SetAngle(k_servo_ch[i], pos);
            s_servo_last[i] = pos;
        }
    }

    if (u >= 1.0f)                           /* 本帧到位 */
    {
        s_seg_active = 0;
        s_hold_until = now + kf->hold_ms;
        s_seq_idx = (uint8_t)((s_seq_idx + 1) % DEMO_N);
    }
}

/* ===== 摇杆速度模式（mcJ）：摇杆值 = 关节角速度 ===== */
#define JOY_MAX_VEL      90.0f    /* 满杆 90°/s */
#define JOY_ACCEL       300.0f    /* 加速度上限 °/s² */
#define JOY_EMA_A         0.3f    /* 速度低通系数 */
#define JOY_TIMEOUT_MS    300     /* 300ms 没新 J 帧：摇杆归零 */

static int      s_joy_axis[4];    /* 最新摇杆值 -100~100 */
static float    s_joy_vel[4];     /* 平滑后的角速度 °/s */
static uint32_t s_last_joy_tick;  /* 最近 J 帧时刻 */
static uint8_t  s_joy_mode;       /* 1=摇杆接管；收到 mcS/mcK 后置 0 */

/* 每 20ms 调：死区 -> 速度 EMA -> 加速度限幅 -> 积分成角度 -> 写 PCA9685 */
static void JoyTask(void)
{
    uint8_t i;
    int axis;
    float vtarget;
    float dv;

    if (!s_joy_mode)                  /* 摇杆没接管时不要动 now/target */
    {
        return;
    }

    if (HAL_GetTick() - s_last_joy_tick > JOY_TIMEOUT_MS)
    {
        for (i = 0; i < 4; i++)
        {
            s_joy_axis[i] = 0;               /* 断连/松手保护 */
        }
    }

    for (i = 0; i < 4; i++)
    {
        axis = s_joy_axis[i];
        if (axis > -5 && axis < 5)
        {
            axis = 0;                        /* 死区 ±5% */
        }

        vtarget = (float)axis / 100.0f * JOY_MAX_VEL;

        /* 速度一阶低通：摇杆噪声不直接变成舵机抖动 */
        s_joy_vel[i] += JOY_EMA_A * (vtarget - s_joy_vel[i]);

        /* 本拍角度增量，加速度限幅防猛冲 */
        dv = s_joy_vel[i] * 0.02f;
        if (dv >  JOY_ACCEL * 0.02f)
        {
            dv =  JOY_ACCEL * 0.02f;
        }
        if (dv < -JOY_ACCEL * 0.02f)
        {
            dv = -JOY_ACCEL * 0.02f;
        }

        s_servo_now[i] += dv;
        if (s_servo_now[i] < 0.0f)
        {
            s_servo_now[i] = 0.0f;
        }
        if (s_servo_now[i] > 180.0f)
        {
            s_servo_now[i] = 180.0f;
        }
        s_servo_target[i] = s_servo_now[i];  /* 和手动/序列共用状态 */

        if (s_servo_now[i] != s_servo_last[i])
        {
            PCA9685_SetAngle(k_servo_ch[i], s_servo_now[i]);
            s_servo_last[i] = s_servo_now[i];
        }
    }
}

/* ===== 串口关键帧队列（mcK 入队 / mcQ 清空）：方式 C ===== */
#define Q_MAX  16

static KeyFrame s_queue[Q_MAX];     /* 队列：复用上面的 KeyFrame 结构 */
static uint8_t  s_q_len;            /* 已排队的帧数 */
static uint8_t  s_q_idx;            /* 当前播放到第几帧 */
static uint8_t  s_q_playing;        /* 1=正在播放队列 */
static uint8_t  s_q_active;         /* 1=正在做某一段过渡 */
static uint32_t s_q_t0;
static uint16_t s_q_ms;
static uint32_t s_q_hold_until;
static float    s_q_start[4];

/* 追加一帧（来自 mcK 命令）；队列满回 ERR */
static void Queue_Push(uint16_t move_ms, uint16_t hold_ms, const int a[4])
{
    uint8_t i;

    if (s_q_len >= Q_MAX)
    {
        Mc_SendLine("ERR\r\n");
        return;
    }

    s_queue[s_q_len].move_ms = move_ms;
    s_queue[s_q_len].hold_ms = hold_ms;
    for (i = 0; i < 4; i++)
    {
        s_queue[s_q_len].a[i] = (uint8_t)a[i];   /* 协议层已限幅 0~180 */
    }
    s_q_len++;
}

/* 每 20ms 调：队列非空且空闲时自动开始，逐帧用五次曲线播放 */
static void QueueTask(void)
{
    const KeyFrame *kf;
    uint8_t i;
    uint32_t now;
    float u, s;

    if (!s_q_playing)
    {
        if (s_q_len == 0)
        {
            return;
        }
        s_q_playing = 1;
        s_q_idx = 0;
        s_q_active = 0;
        s_q_hold_until = HAL_GetTick();
    }

    now = HAL_GetTick();
    if ((int32_t)(now - s_q_hold_until) < 0)     /* 停留中 */
    {
        return;
    }

    kf = &s_queue[s_q_idx];

    if (!s_q_active)                             /* 进入新一段 */
    {
        for (i = 0; i < 4; i++)
        {
            s_q_start[i] = s_servo_now[i];
        }
        s_q_ms = kf->move_ms;
        s_q_t0 = now;
        s_q_active = 1;
    }

    u = (s_q_ms == 0) ? 1.0f
      : (float)(now - s_q_t0) / (float)s_q_ms;
    if (u > 1.0f)
    {
        u = 1.0f;
    }

    /* 五次多项式：起止速度、加速度都为 0 */
    s = (u * u * u) * (10.0f - 15.0f * u + 6.0f * u * u);

    for (i = 0; i < 4; i++)
    {
        float pos = s_q_start[i] + ((float)kf->a[i] - s_q_start[i]) * s;

        s_servo_now[i] = pos;
        s_servo_target[i] = pos;
        if (pos != s_servo_last[i])
        {
            PCA9685_SetAngle(k_servo_ch[i], pos);
            s_servo_last[i] = pos;
        }
    }

    if (u >= 1.0f)                               /* 本帧到位 */
    {
        s_q_active = 0;
        s_q_hold_until = now + kf->hold_ms;
        s_q_idx++;

        if (s_q_idx >= s_q_len)                  /* 整个队列播完 */
        {
            s_q_playing = 0;
            s_q_len = 0;
            s_q_idx = 0;
            Mc_SendLine("DONE\r\n");
        }
    }
}

/* 底盘：电机接好后在这里写麦轮逆运动学 + Motor_Set */
static void ChassisTask(void)
{
    /* TODO: FL=vx-vy-w, FR=vx+vy+w, RL=vx+vy-w, RR=vx-vy+w */
    (void)s_vx;
    (void)s_vy;
    (void)s_w;
}
/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */
  uint8_t i;
  uint8_t moving;
  uint32_t t_servo = 0;
  McCmd cmd;
  int r;
  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_I2C1_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_TIM4_Init();
  MX_USART1_UART_Init();
  MX_USART2_UART_Init();
  MX_USART3_UART_Init();
  /* USER CODE BEGIN 2 */
  /* PCA9685：50Hz，四通道端点 550~2450us，回中 90 度 */
  if (PCA9685_Init(50.0f) == 0)
  {
      uart_log("PCA9685 OK\r\n");
  }
  else
  {
      uart_log("PCA9685 FAIL\r\n");
  }
  for (i = 0; i < 4; i++)
  {
      PCA9685_SetPulseRange(k_servo_ch[i], 550, 2450);
      PCA9685_SetAngle(k_servo_ch[i], 90.0f);
  }

  /* 启动 mc 接收（USART1 调试口 + USART2 ESP32） */
  Mc_Init();
  uart_log("mc ready\r\n");

  /* 步进电机：TIM1 1MHz + PB13/PB14 */
  Step_Init();

  t_servo = HAL_GetTick();
  s_hold_until = HAL_GetTick();      /* 序列立即开始 */
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    /* 1. 收 mc 帧 */
    r = Mc_Poll(&cmd);
    if (r > 0)
    {
        if (cmd.servo_valid)
        {
            s_seq_on = 0;              /* 手动接管，停掉自动序列 */
            s_seg_active = 0;          /* 中止未完成的 S 曲线过渡 */
            s_q_len = 0;               /* 同时清掉动作队列 */
            s_q_playing = 0;
            s_q_active = 0;
            s_joy_mode = 0;            /* 退出摇杆模式 */
            for (i = 0; i < 4; i++) s_servo_target[i] = (float)cmd.servo[i];
        }
        if (cmd.chassis_valid)
        {
            s_vx = cmd.vx;
            s_vy = cmd.vy;
            s_w  = cmd.w;
            s_servo_target[0] = (float)cmd.servo0;
            s_last_c_tick = HAL_GetTick();
        }
        if (cmd.move_valid)
        {
            s_move_override = cmd.move_ms;   /* mcT：0 = 恢复用表内默认 */
        }
        if (cmd.joy_valid)
        {
            /* 只有摇杆真的推了（非全 0）才接管；全 0 的 J 帧不影响队列播放 */
            moving = 0;
            for (i = 0; i < 4; i++)
            {
                s_joy_axis[i] = cmd.axis[i];
                if (cmd.axis[i] > 5 || cmd.axis[i] < -5)
                {
                    moving = 1;
                }
            }
            s_last_joy_tick = HAL_GetTick();
            if (moving)
            {
                s_joy_mode = 1;          /* 摇杆推了才接管 */
                s_seq_on = 0;
                s_seg_active = 0;
                s_q_len = 0;
                s_q_playing = 0;
                s_q_active = 0;
            }
        }
        if (cmd.key_valid)
        {
            s_seq_on = 0;                    /* 队列接管，停掉上电演示 */
            s_seg_active = 0;
            s_joy_mode = 0;
            Queue_Push(cmd.key_move, cmd.key_hold, cmd.key_a);
        }
        if (cmd.clear_valid)
        {
            s_q_len = 0;                     /* mcQ：清空并停止 */
            s_q_playing = 0;
            s_q_active = 0;
            s_q_idx = 0;
        }
        if (cmd.z_valid)
        {
            if (cmd.z_deg == 0.0f)
            {
                Step_Stop();                 /* mcZ,0,0 停止 */
            }
            else
            {
                Step_MoveAngle(cmd.z_deg, cmd.z_rpm);
            }
        }
    }

    /* 步进到位回报（中断只置事件，这里发串口） */
    if (Step_TakeDone())
    {
        Mc_SendLine("DONE\r\n");
    }

    /* 2. 500ms 没有新 C 帧：速度目标归零 */
    if (HAL_GetTick() - s_last_c_tick > 500)
    {
        s_vx = 0.0f;
        s_vy = 0.0f;
        s_w  = 0.0f;
    }

    /* 3. 20ms 周期任务 */
    if (HAL_GetTick() - t_servo >= 20)
    {
        t_servo = HAL_GetTick();
        JoyTask();          /* 摇杆速度模式（收到 J 帧后接管） */
        SeqTask();          /* 上电关键帧演示（收到 J/S/K 后停） */
        QueueTask();        /* 串口下发队列（mcK）播放 */
        ServoTask();        /* 手动 mcS 的 3° 限速跟随 */
        ChassisTask();
    }
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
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

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
