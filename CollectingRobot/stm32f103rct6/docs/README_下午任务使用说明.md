# 下午任务：四电机 + 四舵机 + ESP32 网页控制

目标板：STM32F103C8T6（HAL / CubeMX）+ ESP32（Arduino）
版本：2026-12-08

本包是上午 `中期代码_2026-12-08` 的扩展版：保留点灯、串口协议、PCA9685 扫描/自检，新增

- 4 路 TIM3 PWM（20kHz）+ 8 路方向 GPIO，驱动平替四通道驱动板；
- 麦轮逆运动学 + 归一化 + 10ms 加减速；
- 4 路舵机独立目标角（`$S` 命令），20ms 更新、3° 限速，每通道端点 550–2450µs 可微调；
- USART2 接 ESP32，USART1 接 USB-TTL 调试，USART3 接 iBUS 接收机（任务 1）；
- 四轮编码器计数 + 100ms 测速（FL/FR 定时器、RL/RR EXTI），串口每秒打印 mm/s；
- ESP32 两个例程：`01_uart_test` 纯串口动作序列，`02_web_control` 网页 WASD + 30–100% 速度滑条 + 4 舵机滑条。

> 上午包和下午包不要混用：下午包里的 `main.c / protocol.c` 是升级版，`pca9685.c/h` 与上午相同。直接以本包为准。

---

## 1. 文件清单

```
Core/Inc/protocol.h        $C / $S 协议、双串口来源标记
Core/Src/protocol.c       环形缓冲 + 状态机（USART1/USART2 共用）+ USART3 iBUS 入口
Core/Inc/ibus.h
Core/Src/ibus.c           iBUS 32 字节帧、校验、14 通道、500ms 失效
Core/Inc/motor.h
Core/Src/motor.c          TIM3 四路 PWM + IN1/IN2 方向
Core/Inc/encoder.h
Core/Src/encoder.c        四轮计数 + 100ms 测速（TIM2/TIM4 + PA4/PA8 EXTI）
Core/Inc/pca9685.h
Core/Src/pca9685.c        PCA9685 驱动（同上午）
Core/Src/main.c           初始化、自检、10ms/20ms 任务、命令分发
../03_ESP32_测试与网页/01_uart_test/   纯串口动作序列
../03_ESP32_测试与网页/02_web_control/ WiFi AP + 网页控制
```

---

## 2. CubeMX 配置

工程仍为 `STM32F103C8Tx`，在上午配置基础上补齐下面几项。

### 2.1 时钟与调试

| 项目 | 配置 |
|---|---|
| SYS → Debug | **Serial Wire**（释放 PB3/PB4，保留 PA13/PA14） |
| RCC → HSE | Crystal/Ceramic Resonator 8MHz |
| Clock | HCLK 72MHz，APB1 36MHz，APB2 72MHz，Flash Latency 2 |

### 2.2 GPIO

| 引脚 | 模式 | 用途 |
|---|---|---|
| PC13 | GPIO_Output，初始 High | 板载 LED（低电平亮） |
| PB12 / PB13 | GPIO_Output，初始 Low | FL 的 IN1 / IN2 |
| PB14 / PB15 | GPIO_Output，初始 Low | FR 的 IN1 / IN2 |
| PB3 / PB4 | GPIO_Output，初始 Low | RL 的 IN1 / IN2（JTAG 已关） |
| PB5 / PB2 | GPIO_Output，初始 Low | RR 的 IN1 / IN2 |

### 2.3 TIM3（4 路 PWM，20kHz）

| 项目 | 值 |
|---|---|
| Clock Source | Internal Clock |
| Channel1–4 | PWM Generation CH1–CH4 |
| Prescaler | 0 |
| Counter Period (ARR) | 3599 |
| Pulse | 0 |
| CH Polarity | High |
| Auto-reload preload | Enable |

引脚由 CubeMX 自动分配：CH1=PA6、CH2=PA7、CH3=PB0、CH4=PB1。

> 如果驱动板在 20kHz 下发热明显，把 ARR 改成 7199（10kHz），同时把 `motor.c` 的 `PWM_MAX` 改成 7199。

### 2.4 TIM2 / TIM4（编码器）

| 项目 | 值 |
|---|---|
| Combined Channels | Encoder Mode |
| Encoder Mode | TI1 and TI2 |
| Counter Period | 65535 |
| Input Filter | 10（编码器线较长时抗噪） |
| 引脚 | TIM2: PA0/PA1；TIM4: PB6/PB7 |

### 2.5 RL/RR 编码器 EXTI

| 项目 | 配置 |
|---|---|
| PA4 / PA8 | GPIO_EXTI，Both Edges，Pull-up（RL/RR 的 A 相） |
| PA5 / PA11 | GPIO_Input，Pull-up（RL/RR 的 B 相） |
| NVIC | 勾 EXTI4 和 EXTI9_5 |

### 2.6 串口与 I2C

| 外设 | 配置 |
|---|---|
| USART1 | PA9 TX / PA10 RX，115200 8N1，**NVIC 勾 USART1 global interrupt** |
| USART2 | PA2 TX / PA3 RX，115200 8N1，**NVIC 勾 USART2 global interrupt** |
| USART3 | PB11 RX（iBUS），115200 8N1，**NVIC 勾 USART3 global interrupt**；PB10 不用接 |
| I2C1 | PB8 SCL / PB9 SDA，Standard 100kHz |

### 2.7 生成与加文件

1. 生成代码；
2. 把本包 `Core/Inc`、`Core/Src` 的文件加入工程（同名文件覆盖上午版本）；
3. 用本包 `main.c` 替换生成的 `main.c`；
4. Keil 勾 **Use MicroLIB**；CubeIDE 无需额外设置。

---

## 3. 接线

### 3.1 四路驱动

| 轮 | PWM | IN1 | IN2 | 电机线 |
|---|---|---|---|---|
| 左前 FL | PA6 (TIM3_CH1) | PB12 | PB13 | 驱动 CH1 输出 |
| 右前 FR | PA7 (TIM3_CH2) | PB14 | PB15 | 驱动 CH2 输出 |
| 左后 RL | PB0 (TIM3_CH3) | PB3 | PB4 | 驱动 CH3 输出 |
| 右后 RR | PB1 (TIM3_CH4) | PB5 | PB2 | 驱动 CH4 输出 |

- 驱动板逻辑电源按板子要求接（3.3V 或 5V），**信号地、电机电源地、C8T6 地必须共地**；
- 电机 12V 从电池经 15A 保险和机械开关进驱动板，不要从 C8T6 取；
- 驱动板若有 EN/使能脚，全部拉高（或接到 3.3V）；
- **如果驱动是 PWM+DIR 两线制**：只接 PWM 和 IN1（IN2 悬空即可），本代码可直接用（DIR=IN1，前进为 1）；DIR 极性反了就把 `motor.c` 对应 `INVERT_xx` 改成 1；
- 车轮悬空再上电，先单轮确认方向。

### 3.2 编码器

| 编码器 | C8T6 | 说明 |
|---|---|---|
| FL | PA0 / PA1 | TIM2 CH1/CH2，3.3V/GND/A/B，4 倍频 |
| FR | PB6 / PB7 | TIM4 CH1/CH2，3.3V/GND/A/B，4 倍频 |
| RL | PA4 / PA5 | A=PA4 双边沿 EXTI，B=PA5，2 倍频 |
| RR | PA8 / PA11 | A=PA8 双边沿 EXTI，B=PA11，2 倍频 |

串口每秒打印 `SPD FL=... FR=... RL=... RR=... mm/s | ENC ...`；手转任意一个轮，对应速度/计数应变化。RL/RR 的方向反了交换 A/B 两根线。轮径不是 65mm 时改 `encoder.c` 的 `WHEEL_DIAMETER_MM`。

### 3.3 舵机与 ESP32

- 舵机板：3V3/GND/PB8/PB9，A5–OE 必须割开并接 GND，6V 从 UBEC 进 V+；
- 舵机 U4/U5/U8/U9 = CH2/CH3/CH6/CH7；
- 舵机端点默认 550–2450µs，在 `main.c` 的 `k_servo_min_us / k_servo_max_us` 里按通道改；0°/180° 有堵转声就收 20–50µs；
- ESP32：5V 供电，GND 共地，**GPIO17(TX) → PA3(RX)**，**GPIO16(RX) → PA2(TX)**；
- 若是 ESP32-WROVER（带 PSRAM），GPIO16/17 可能被占用，改用 GPIO25/26，并同步改两个例程里的 `CarSerial.begin(..., 16, 17)`；
- 接收机：5V/GND，**iBUS → PB11**；CH6 拨高 = 接收机接管底盘，CH5 = CH2 舵机；
- USB-TTL：PA9→RX、PA10→TX、GND。

ESP32 烧录：Arduino IDE 装 esp32 开发板包，板子选 **ESP32 Dev Module**，串口监视器 115200；5V 电源建议 ≥1A（WiFi 发射峰值约 500mA）。

---

## 4. 协议

| 帧 | 含义 |
|---|---|
| `$C,vx,vy,w,servo#` | 底盘速度 + CH2 舵机角 |
| `$S,a2,a3,a6,a7#` | CH2/CH3/CH6/CH7 四个舵机角，0–180 |

- `vx` 前后、`vy` 左右、`w` 自转，建议 -1.0 – +1.0（解析允许 ±3）；
- `servo` 只影响 CH2；四舵机独立控制用 `$S`；
- ESP32 发的 `$C` 超过 500ms 没更新，底盘目标自动归零（断线停）；USB-TTL 发的单帧保持 2s，方便调车；
- USB-TTL 发的帧会回 `OK ...` / `ERR`；ESP32 发的帧不回，避免 10Hz 刷屏；
- 调试时不要同时用 USB-TTL 和 ESP32 发帧（两路共用一个解析缓冲，可能拼帧）；
- 非法帧、超时半帧、角度越界都回 `ERR`（仅 USB-TTL）。

接收机（iBUS，任务 1）：

- `CH6 > 1500` 时接收机接管底盘，`CH1→vy`、`CH2→vx`、`CH4→w`、`CH5→CH2` 舵机；CH6 低时回到 ESP32/USB 控制；
- 500ms 没有新 iBUS 帧，接收机失效、底盘归零；
- 串口每秒打印 `RC CH1..CH6`，CH6 高时带 `ARM`；没有接收机时打印 `RC ---`。

麦轮公式（代码 `ChassisTask()`）：

```
FL = vx - vy - w
FR = vx + vy + w
RL = vx + vy - w
RR = vx - vy + w
```

再除以 `max(|FL|,|FR|,|RL|,|RR|,1)` 归一化，10ms 内最多变化 0.05，避免猛冲。

---

## 5. 测试顺序

### 5.1 不上 12V，只上逻辑电

1. USB-TTL 打开 115200，复位 C8T6；
2. 应看到 `I2C scan`、`found 0x40`、`PCA9685 init OK, 50Hz, servo 550-2450us`、四舵机逐个自检；
3. 发 `$C,0,0,0,90#` → 回 `OK C ...`，车轮不动（目标为 0）；
4. 发 `$S,0,90,180,45#` → 回 `OK S ...`，四个舵机分别到 0/90/180/45。

### 5.2 上车架（轮子悬空）再上 12V

| 命令 | 预期 |
|---|---|
| `$C,0.3,0,0,90#` | 四轮同向，车“前进” |
| `$C,0,0,0,90#` | 停车 |
| `$C,-0.3,0,0,90#` | 四轮反向 |
| `$C,0,-0.3,0,90#` | 左平移 |
| `$C,0,0.3,0,90#` | 右平移 |
| `$C,0,0,0.3,90#` | 原地左转 |
| `$C,0,0,-0.3,90#` | 原地右转 |

单个轮子方向反了：交换该电机 M+/M-，或把 `motor.c` 顶部对应的 `INVERT_xx` 改成 1。
前进对、平移/自转不对：检查轮子是否按麦轮 X 型安装（辊子方向），以及左右电机是否装反。

### 5.3 接收机与四轮测速

1. 接收机 5V/GND、iBUS→PB11，先只给逻辑电；
2. 串口每秒打印 `RC CH1..CH6`，拨杆数值跟着变；CH6 拨高出现 `ARM`；
3. 上 12V、轮子悬空，CH6 高：CH2 前进/后退、CH1 平移、CH4 自转、CH5 舵机；
4. 关遥控器，500ms 内底盘停；
5. 手转四个轮，`SPD` 和 `ENC` 的四个数都应变化；推车直行时 SPD 符号与方向一致。

### 5.4 ESP32 串口测试

1. 烧录 `01_uart_test`；
2. ESP32 与 C8T6 共地，GPIO17→PA3、GPIO16→PA2；
3. 打开 Arduino 串口监视器 115200，能看到每帧；
4. 车应依次前进、后退、平移、自转，最后四个舵机摆动。

### 5.5 网页控制

1. 烧录 `02_web_control`；
2. 手机/电脑连 WiFi `MechaCar`，密码 `12345678`；
3. 浏览器打开 `http://192.168.4.1`；
4. 按住 W/A/S/D/Q/E 控制，松开即停；“停”立即归零（按住期间网页每 100ms 重发一次）；
5. 速度滑条拨到 30/60/100%，同方向速度应明显不同；
6. 四个滑条分别控制 CH2/CH3/CH6/CH7；
7. 演示断线保护：按住 W 不放，直接关手机 WiFi 或退出网页，ESP32 500ms 内清零、车停；再让 ESP32 断电，C8T6 也会在 500ms 内停。

---

## 6. 常见问题

| 现象 | 检查 |
|---|---|
| 某个轮不转 | 该路 PWM/IN1/IN2 是否接对；驱动 EN 是否拉高；12V 是否到驱动 |
| 轮子方向反 | 交换 M+/M-，或改 `motor.c` 的 `INVERT_xx` |
| 前进正常、平移不对 | 麦轮辊子方向/左右轮安装；确认四轮都是麦轮 |
| 电机啸叫/无力 | PWM 是否 20kHz；驱动逻辑电源是否正常；电池电压是否过低 |
| 编码器不计数 | A/B 是否接反、VCC 是否 3.3V、GND 是否共地；手转看 `ENC` 打印 |
| ESP32 发了没反应 | GPIO17→PA3、GPIO16→PA2 是否交叉；USART2 NVIC 是否勾选；是否共地 |
| 网页能开但车不动 | ESP32 串口监视器看是否在发 `$C`；C8T6 是否收到（USART2 中断） |
| 车停下后缓慢溜车 | 当前为 coast（IN1=IN2=0）；需要刹车可改成 IN1=IN2=1 |
| 舵机不动但 I2C 扫到 0x40 | A5–OE 是否已割开接 GND；6V 是否上电；通道是否 CH2/3/6/7 |
| 舵机 0/180 持续响/发热 | 端点顶住 | 把 `main.c` 对应通道的 min 加、max 减 20–50µs |
| 串口一直 `RC ---` | iBUS 是否接 PB11；USART3 是否 115200 且开 NVIC；接收机是否对频、共地 |
| 有 RC 数值但不 ARM | 遥控器 CH6 没设置开关，或 CH6 不在高位（>1500） |
| RL/RR 不计数 | PA4/PA8 是否 EXTI 双边沿、开 EXTI4/EXTI9_5、Pull-up；A/B 是否接反 |

---

## 7. 任务 4 验收对应

- 4 轮独立正反转：5.2 表单轮/四轮命令；
- 差速左右转、平移、自转：5.2 表；
- 速度档可调：网页滑条 30/60/100%，串口也可发 0.3/0.6/1.0；
- 编码器手转有计数/测速：看每秒 `SPD ... mm/s | ENC ...` 四个轮；
- 接收机对频/解包：5.3，`RC` 打印 + CH6 ARM + 摇杆控制；
- 舵机端点：0/90/180 不顶、不持续响；
- 不猛冲：10ms 加减速限幅已在代码里。

任务 5 的断线停、网页控制由 `02_web_control` 覆盖；任务 2 的 `OK/ERR` 仍可用 USB-TTL 演示。
