# STM32F103C8T6 最小系统板 CubeMX 配置（对应 02 工程）

> 如果直接用本包 `MDK-ARM/servo_c8t6.uvprojx`，可以跳过本文；本文用于自己新建或重新生成工程时对照。

## 1. 新建工程

- File → New Project → 搜索 `STM32F103C8` → 选 **STM32F103C8Tx** → Start Project。

## 2. System Core

| 项目 | 设置 |
|---|---|
| SYS → Debug | **Serial Wire**（必须；否则 PB3/PB4 被 JTAG 占用） |
| SYS → Timebase Source | SysTick（默认） |
| RCC → HSE | **Crystal/Ceramic Resonator** |

## 3. Clock Configuration

- Input frequency：**8 MHz**
- PLL Source：HSE，PLLMul：**×9**
- SYSCLK：**72 MHz**；AHB /1（72）；APB1 /2（**36**）；APB2 /1（**72**）
- Flash Latency：**2 WS**

## 4. GPIO

| 引脚 | 模式 | 初始电平 | 用途 |
|---|---|---|---|
| PC13 | Output Push-Pull，Low speed | High | 板载 LED（低电平亮） |
| PB12 / PB13 | Output Push-Pull | Low | FL 的 IN1 / IN2 |
| PB14 / PB15 | Output Push-Pull | Low | FR 的 IN1 / IN2 |
| PB3 / PB4 | Output Push-Pull | Low | RL 的 IN1 / IN2（依赖 Serial Wire） |
| PB5 / PB2 | Output Push-Pull | Low | RR 的 IN1 / IN2 |
| PA4 / PA8 | GPIO_EXTI，Both Edges，Pull-up | — | RL / RR 编码器 A 相 |
| PA5 / PA11 | Input，Pull-up | — | RL / RR 编码器 B 相 |

完整版（07）额外用到 PA12/PA15（步进）和 PC14/PC15（限位），02 不需要。

## 5. Timers

### TIM3（四路 PWM，20 kHz）

| 项目 | 值 |
|---|---|
| Clock Source | Internal Clock |
| Channel 1–4 | PWM Generation CH1–CH4 |
| Prescaler | 0 |
| Counter Period（ARR） | **3599** |
| Pulse | 0 |
| CH Polarity | High |
| Auto-reload preload | Enable |

引脚：CH1=PA6、CH2=PA7、CH3=PB0、CH4=PB1。

### TIM2 / TIM4（编码器）

| 项目 | 值 |
|---|---|
| Combined Channels | Encoder Mode |
| Encoder Mode | TI1 and TI2 |
| Prescaler | 0 |
| Counter Period | 65535 |
| Input Filter（IC1/IC2） | 10 |
| 引脚 | TIM2：PA0/PA1；TIM4：PB6/PB7 |

## 6. Connectivity

| 外设 | 模式 / 参数 | 引脚 | NVIC |
|---|---|---|---|
| USART1 | Asynchronous，115200，8N1，无流控 | PA9 TX / PA10 RX | 勾 USART1 global interrupt |
| USART2 | 同上 | PA2 TX / PA3 RX | 勾 USART2 global interrupt |
| USART3 | 同上 | PB10 TX / PB11 RX | 勾 USART3 global interrupt |
| I2C1 | I2C，Standard Mode，100 kHz | PB8 SCL / PB9 SDA | 不需要中断 |

说明：

- USART3 只接 **PB11（RX）** 给 iBUS，PB10 不用接线，但初始化会一起生成。
- I2C1 选 PB8/PB9 时 CubeMX 会自动加 `__HAL_AFIO_REMAP_I2C1_ENABLE()`（重映射），生成后不要删。

## 7. NVIC

- USART1 / USART2 / USART3 global interrupt：Enable。
- EXTI line4 interrupt：Enable（PA4）。
- EXTI line[9:5] interrupt：Enable（PA8）。
- 优先级默认即可（0）。

## 8. Project Manager

- Project → Toolchain/IDE：**MDK-ARM**，Min Version **V5**。
- Code Generator：
  - Copy only the necessary library files；
  - **Generate peripheral initialization as a pair of '.c/.h' files per peripheral**（必须勾，才会生成 gpio.c / tim.c / usart.c / i2c.c）；
  - Keep User Code when re-generating。
- Generate Code。

## 9. Keil 里还要做的事

1. 打开 `MDK-ARM/*.uvprojx`；
2. Options for Target → Target → 勾 **Use MicroLIB**（`printf` 走 fputc 需要）；
3. 把 02 的 `motor.c / encoder.c / pca9685.c / protocol.c / ibus.c / main.c` 和对应头文件加入工程（或直接用本包现成工程）；
4. F7 编译、F8 下载。

## 10. 常见坑

- 蓝 pill 的 **PC14/PC15 若焊了 32.768 kHz 晶振**，不要拿它们做限位输入（完整版才用到）。
- PA15/PB3/PB4 只有在 SYS Debug = **Serial Wire**（NOJTAG）时才能当 GPIO。
- HSE 必须是 **8 MHz**；晶振不起振先查焊接和负载电容。
- TIM3 的 ARR 若改成 7199（10 kHz），`motor.c` 的 `PWM_MAX` 要同步改。
- 编译报 `stm32f103xb.h` 找不到：CubeMX 生成的 `Drivers/CMSIS/Device/ST/STM32F1xx/Include` 缺文件时，从 STM32Cube_FW_F1 包里补 `stm32f103xb.h`。
