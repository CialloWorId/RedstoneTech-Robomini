# C8T6 四电机四舵机工程（训练包 02 转 Keil）

## 1. 工程信息

- 器件：STM32F103C8T6（C8，64KB Flash / 20KB RAM）
- 工程：`MDK-ARM/servo_c8t6.uvprojx`，Keil MDK 5.40 / ARMCC V5.06，Use MicroLIB
- 源码：训练包 02 的 main / motor / encoder / pca9685 / protocol / ibus **原样使用**
- 生成层：TIM2/TIM4 编码器、TIM3 四路 20kHz PWM、USART1/2/3、I2C1（PB8/PB9）、EXTI4/EXTI9_5、SWD（释放 PB3/PB4）
- 编译结果：0 错误 0 警告，Code 16.4KB，RAM 约 2.5KB
- 预编译固件：`MDK-ARM/servo_c8t6/servo_c8t6.hex`

## 2. 烧录

蓝 pill 的 4 针 SWD（以板上丝印为准）：3.3V / SWDIO / SWCLK / GND。

ST-Link 10 针口：1→3.3V、2→SWDIO、3→GND、4→SWCLK（20 针口用 1/4/7/9）。

- Keil：打开 `MDK-ARM/servo_c8t6.uvprojx` → F7 编译 → F8 下载；
- 或 CubeProgrammer 命令行：
  `STM32_Programmer_CLI.exe -c port=SWD freq=900 mode=normal -w servo_c8t6.hex -v -rst`

第一次烧通蓝 pill，也顺便验证了 ST-Link 和接线。

## 3. 接线表

### 3.1 四路驱动（平替四通道驱动板）

| 轮 | PWM | IN1 | IN2 |
|---|---|---|---|
| 左前 FL | PA6（TIM3_CH1） | PB12 | PB13 |
| 右前 FR | PA7（TIM3_CH2） | PB14 | PB15 |
| 左后 RL | PB0（TIM3_CH3） | PB3 | PB4 |
| 右后 RR | PB1（TIM3_CH4） | PB5 | PB2 |

- 驱动板 EN/使能脚拉高；逻辑电源 3.3V 或 5V 按驱动板要求；
- PWM+DIR 两线制：只接 PWM 和 IN1，IN2 悬空；
- 电机 12V 经 15A 保险 + 机械开关进驱动板，不要从 C8T6 取电。

### 3.2 编码器

| 编码器 | A 相 | B 相 | 电源 |
|---|---|---|---|
| FL | PA0（TIM2_CH1） | PA1（TIM2_CH2） | 3.3V / GND |
| FR | PB6（TIM4_CH1） | PB7（TIM4_CH2） | 3.3V / GND |
| RL | PA4（EXTI4） | PA5 | 3.3V / GND |
| RR | PA8（EXTI9_5） | PA11 | 3.3V / GND |

### 3.3 舵机板（PCA9685）

- C8T6：PB8 → SCL，PB9 → SDA，3V3、GND；
- 舵机板 V+ 接 6V（UBEC ≥8A），A5–OE 必须割开并接 GND；
- 舵机接 CH2 / CH3 / CH6 / CH7。

### 3.4 串口

| 外设 | C8T6 | 对端 |
|---|---|---|
| USB-TTL 调试 | PA9（TX） | TTL 的 RX |
| | PA10（RX） | TTL 的 TX |
| ESP32 | PA3（USART2_RX） | ESP32 GPIO17（TX） |
| | PA2（USART2_TX） | ESP32 GPIO16（RX） |
| iBUS 接收机 | PB11（USART3_RX） | 接收机 iBUS 信号 |

ESP32 5V 供电（≥1A），与 C8T6 共地。

### 3.5 其它

- 板载 LED：PC13（低电平亮）；
- 所有模块 GND 必须共地：C8T6、四路驱动、舵机板、ESP32、接收机、12V 电源地。

## 4. 上电与测试顺序

1. 只上逻辑电（C8T6 USB、驱动逻辑、舵机板 6V），USB-TTL 115200：
   - 应看到 `I2C scan`、`found 0x40`、`PCA9685 init OK`，四个舵机逐个自检；
   - 发 `$C,0,0,0,90#` 回 `OK C ...`；发 `$S,0,90,180,45#` 四个舵机到位。
2. 轮子悬空再上 12V，按 02 包的 README 第 5.2 节逐条测试方向和麦轮动作。
3. 手转四个轮，串口每秒的 `SPD ... | ENC ...` 应变化。
4. 接收机对频后看 `RC` 打印，CH6 拨高出现 `ARM`。
5. ESP32 烧 `03_ESP32_测试与网页` 里的例程，先串口、再网页。

## 5. 说明

- 本工程是训练包 02 的 C8T6 版，功能为四电机 + 四舵机 + ESP32 + 编码器 + iBUS；不包含步进、限位、急停和 `$U/$D/$H/$P/$Z/$R`（这些在 07 完整版里）。
- 工程保留了 `stepper.c` 和 TIM1 初始化（来自完整版生成层，02 未调用，不影响功能）。如果不需要，可在工程里移除 `stepper.c`，并删除 `stm32f1xx_it.c` 里的 `TIM1_UP_IRQHandler` 和 `stepper.h` 引用。
- 蓝 pill 的 PC14/PC15 如果焊了 32.768kHz 晶振，本工程把它们配成输入上拉（未使用），不影响功能。
