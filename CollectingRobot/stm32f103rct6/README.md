# 机甲杯 2027 中期电控代码（STM32F103C8T6）

本目录为中期考核（2026-12-20）电控部分代码。主控使用江协 STM32F103C8T6 最小系统板（自制 RCT6 主控板因芯片批次问题暂缓，后续替换）。

## 1. 功能

- 4× JGB37-520 减速电机驱动：TIM3 四路 PWM（20 kHz）+ 方向 GPIO，麦轮逆运动学
- 4× MG996R 舵机：PCA9685（I2C1，地址 0x40，50 Hz，550–2450 µs）
- 串口调试：USART1 115200，文本帧 `$C,...#` / `$S,...#`，回 `OK` / `ERR`
- ESP32 网页远程控制：USART2，20 Hz 下发 `$C`，断连 500 ms 目标速度归零
- 四轮编码器测速：FL/FR 硬件编码器（TIM2/TIM4），RL/RR EXTI 双边沿
- iBUS 接收机：USART3 已预留解析（本版本未接接收机）

## 2. 目录结构

| 目录 | 说明 |
|---|---|
| `servo_c8t6/` | 舵机 + 串口固件（中期任务 2、3），Keil 工程 `MDK-ARM/servo_c8t6.uvprojx` |
| `servo_c8t6_full/` | 集成固件（底盘 + 舵机 + 编码器 + iBUS + 步进） |
| `servo_c8t6_motor_test/` | 四路电机 PWM 方向测试固件，烧 `motor_test.hex` |
| `esp32/01_uart_test/` | ESP32 串口链路测试（Arduino） |
| `esp32/02_web_control/` | ESP32 网页控制（AP: `MechaCar` / `12345678`，http://192.168.4.1） |
| `docs/` | 接线表、CubeMX 配置、通信协议 v1.1 |

## 3. 硬件清单

- 江协 STM32F103C8T6 最小系统板（64 KB Flash / 20 KB RAM）
- 3S 12 V 锂电池 + UBEC 6 V（舵机供电）+ 5 V（逻辑）
- JGB37-520 12 V 333 RPM 减速电机 ×4（11 PPR 霍尔编码器）
- 双路直流电机驱动板 ×2（PWM+DIR 或 PWM+IN1+IN2，≥3 A/路）
- 自制 PCA9685 舵机驱动板（I2C 0x40，SCL/SDA 需 4.7 kΩ 外部上拉）
- MG996R 舵机 ×4（接 U4/U5/U8/U9，对应 PCA9685 CH0–CH3）
- ESP32 开发板（WiFi 网页上位机）
- ST-Link V2（SWD 烧录）

## 4. 引脚表

| 功能 | 引脚 |
|---|---|
| USART1 调试串口 | PA9 / PA10（115200 8N1） |
| USART2 ESP32 | PA2 / PA3 |
| USART3 iBUS（预留） | PB10 / PB11 |
| I2C1（PCA9685） | PB8 = SCL，PB9 = SDA |
| 电机 PWM FL/FR/RL/RR | PA6 / PA7 / PB0 / PB1（TIM3 CH1–CH4） |
| 电机方向 FL | PB12 / PB13 |
| 电机方向 FR | PB14 / PB15 |
| 电机方向 RL | PB3 / PB4 |
| 电机方向 RR | PB5 / PB2 |
| 编码器 FL | PA0 / PA1（TIM2 CH1/CH2） |
| 编码器 FR | PB6 / PB7（TIM4 CH1/CH2） |
| 编码器 RL | PA4 / PA5（EXTI，A 相双边沿） |
| 编码器 RR | PA8 / PA11（EXTI，A 相双边沿） |
| 状态 LED | PC13 |

驱动板为 PWM+DIR 类型时：DIR 接 IN1，IN2 悬空（固件方向逻辑兼容）。

## 5. 通信协议（v1.1）

- 底盘：`$C,<vx>,<vy>,<w>,<servo>#`，vx/vy/w ∈ [-1,1]，servo ∈ [0,180]
- 舵机：`$S,<a2>,<a3>,<a6>,<a7>#`，每项 0–180
- 应答：完整帧回 `OK`，解析失败回 `ERR`
- 保护：500 ms 未收到新指令，目标速度归零；加速限幅每 10 ms 更新
- 麦轮逆运动学：FL=vx−vy−w，FR=vx+vy+w，RL=vx+vy−w，RR=vx−vy+w（归一化后乘 PWM 满量程）

详见 `docs/机甲杯2027_通信协议_v1.1_2026-12-10.pdf`。

## 6. 编译与烧录

1. Keil MDK 5 + STM32F1xx DFP，打开 `servo_c8t6/MDK-ARM/servo_c8t6.uvprojx`
2. 目标 `STM32F103C8`，Compiler ARMCC V5.06，MicroLIB
3. Build（0 Error）→ ST-Link SWD 下载
4. 或命令行烧录：

```
STM32_Programmer_CLI.exe -c port=SWD freq=900 mode=normal -w servo_c8t6.hex -v -rst
```

5. 串口助手：COM 口 115200 8N1，文本模式。上电横幅打印 I2C 扫描与 PCA9685 自检（约 10 s，属正常）。

## 7. 当前验收状态（2026-12-12）

- [x] 串口 `$C` / `$S` 收发正常，`OK` / `ERR` 应答
- [x] PCA9685 扫描到 0x40，四舵机 0/90/180 全部动作（实际通道 CH0–CH3）
- [x] 舵机 6 V 轨实测 6.2 V
- [ ] 底盘四电机（驱动板待到货）
- [ ] 编码器测速
- [ ] ESP32 网页整车控制
- [ ] 演示视频链接（待补）

## 8. 勘误记录

1. 自制舵机板 I2C 无外部上拉：STM32F1 的 AF_OD 引脚不支持内部上拉，需在 SCL/SDA 各加 4.7 kΩ 上拉到 3.3 V（已补，扫描到 0x40）。
2. 舵机板保险丝 F1 焊盘一度开路，导致 6 V 轨无输出；重焊后 U4 实测 6.2 V。
3. 本板 U4/U5/U8/U9 实际对应 PCA9685 CH0–CH3，固件 `k_servo_ch = {0,1,2,3}`（指南中 CH2/3/6/7 不适用本板）。
