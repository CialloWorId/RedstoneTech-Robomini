# 四路电机 PWM 测试（C8T6）

> 工程：`E:\robo\servo_c8t6_motor_test\MDK-ARM\servo_c8t6.uvprojx`
> 预编译固件：`E:\robo\servo_c8t6_motor_test\motor_test.hex`
> 作用：只验证“四路驱动 + 四个电机”的接线和方向，不接编码器、舵机、ESP32。

## 1. 固件会做什么

上电后自动循环：

1. M1 → M4 逐个：正转 30% → 60% → 100%，停，反转 30% → 100%，停；
2. 四轮同时正转 50% 2 秒 → 反转 50% 2 秒 → 停 1 秒；
3. 重复。

串口 115200 会打印当前步骤（`M1 forward 30%` 等）；PC13 灯每测完一个电机翻转一次。

对应关系：**M1=FL，M2=FR，M3=RL，M4=RR**。

## 2. 硬件清单

- 江协 C8T6 最小系统板（已烧通过）
- ST-Link（V2J47S7）
- USB-TTL（CH340，COM3）
- 3S 电池 + XT60 线
- UBEC（拨 5.0V，给逻辑和舵机备用）
- 四路驱动板 **或** 两块双路驱动板（PWM+DIR 或 PWM+IN1+IN2）
- 4× JGB37-520 电机
- 杜邦线、12V 保险/开关（有就接）

## 3. 接线

### 3.1 电源（先接电源，量完再插电机）

```
3S 电池 ── 总保险/开关 ── 12V ── 驱动板 VM / GND
3S 电池 ── UBEC 输入 ── 5.0V 输出 ── 驱动板逻辑 VCC、C8T6 5V
所有 GND 共地（电池、UBEC、驱动、C8T6、USB-TTL）
```

- UBEC 跳线拨 **5.0V**；
- 先量：电池 11.1–12.6V、UBEC 输出 5.0V、驱动 VM 12V；
- 上电前用通断档确认电源正负极不短路。

### 3.2 信号（C8T6 → 驱动）

| 电机 | PWM | IN1 / DIR | IN2 |
|---|---|---|---|
| FL（M1） | PA6 | PB12 | PB13 |
| FR（M2） | PA7 | PB14 | PB15 |
| RL（M3） | PB0 | PB3 | PB4 |
| RR（M4） | PB1 | PB5 | PB2 |

- 驱动板是 **PWM+DIR**（两线）：只接 PWM 和 IN1，**IN2 不接**；
- 驱动板是 **PWM+IN1+IN2**（三线）：三根都接；
- 驱动板的 **ENA/EN** 全部拉高（接 5V 或 3.3V，按板子标注）；
- 两块双路板：板 1 的 A 路=FL、B 路=FR；板 2 的 A 路=RL、B 路=RR。

### 3.3 电机

- 驱动板 OUT+/OUT− → JGB37-520 两根电机线；
- **编码器这轮不接**；
- 轮子离地悬空。

### 3.4 串口与烧录

- USB-TTL：RX→PA9、TX→PA10、GND→GND；115200 8N1；
- ST-Link：3.3V/SWDIO/SWCLK/GND → 江协板 SWD；
- BOOT0 = 0。

## 4. 烧录

**Keil**：打开 `MDK-ARM/servo_c8t6.uvprojx` → F7 编译 → F8 下载。

**命令行（CubeProgrammer CLI）**：

```
STM32_Programmer_CLI.exe -c port=SWD freq=900 mode=normal -w motor_test.hex -v -rst
```

路径：`E:\STM32CUBEPRO\bin\STM32_Programmer_CLI.exe`。
烧完复位，串口应出现：

```
MOTOR TEST 4ch PWM + DIR
FL PA6/PB12/PB13  FR PA7/PB14/PB15
RL PB0/PB3/PB4    RR PB1/PB5/PB2
M1 forward 30%
...
```

## 5. 预期现象与判读

- M1 正转 30/60/100%：越来越快；停；反转 30/100%；然后 M2、M3、M4；
- 最后四轮同时 50% 正转/反转；
- 某个轮方向相反：交换该电机的两根线（或调换 IN1/IN2）；
- 某个轮不转：查该路 PWM/IN、EN 是否拉高、12V 是否到驱动、保险是否断。

## 6. 故障排查

| 现象 | 检查 |
|---|---|
| 全部不转 | 12V 是否到驱动；EN 是否拉高；GND 是否共地 |
| 只有一个不转 | 该路 PWM/IN1/IN2 接错；驱动该路坏；电机线断 |
| 一上电就转 | PWM/DIR 接错或浮空；先断电检查 IN1/IN2 |
| 方向反 | 交换电机两根线，或 IN1/IN2 对调 |
| 驱动发热/保护 | 电机堵转、电流过大；先空载，轮子离地 |
| 串口无打印 | TX/RX 交叉、GND、COM 口、115200 |

## 7. 注意

- 轮子必须悬空再上 12V；
- 第一次上电手放在电池插头上，冒烟/发烫立刻拔；
- 不要带电插拔电机线；
- 5V 和 12V 不要接混；
- 测完这轮，记得重新烧回 02 主固件（四电机+四舵机+ESP32）。
