# 硬件c8t6测试



## 自制舵机驱动板（i2c）驱动四个舵机测试（有S型速度曲线）
演示视频链接：https://www.bilibili.com/video/BV194yNzNE9H/



## 42步进电机（有用来校准的磁编码器）测试
演示视频链接：https://www.bilibili.com/video/BV1FdC9z2E5T/



## 底盘四路电机速度控制（任务4）+ 网页远程遥控（任务5）
演示视频链接：https://www.bilibili.com/video/BV1a5UYzQEn1/

- 底盘：JGB37-520 编码器减速电机 ×4（11 线，减速比 30，轮径 65mm）+ 麦克纳姆轮，接松甲四路编码器电机驱动模块（UART 115200，模块内部按编码器做速度闭环）
- 任务 4（C8T6）：串口发 `mcC,vx,vy,w,servo0`（`vx/vy/w` 为 −1~1，正好对应 20%/50%/100% 三档：0.2/0.5/1.0）→ 麦轮逆运动学 + 斜坡 → 每 50ms 通过 USART3 发 `$Car:fl,fr,rl,rr!`（m/s）；每 100ms 读编码器换算轮速，每秒打印 `SPD a b c d mm/s OK`（`--` 表示模块没回包）
- 任务 5（ESP32）：网页摇杆版单文件固件，ESP32 自开热点，手机/电脑浏览器直接遥控；同一套逆运动学/斜坡/看门狗，网页实时显示四轮实测速度；电脑浏览器还支持 WASD 键盘

## 代码

- `stepper/`：四路舵机 + 步进电机的代码
- `servo/`：四路舵机的代码，没加步进
- `task4/`：任务4 的 C8T6 工程（底盘速度控制 + 舵机；`hex/` 里是闭环版 `1.hex` 和开环版备份 `1_openloop_backup.hex`）
- `task5_esp32/esp32_task45.ino`：任务5 网页摇杆版（ESP32 Dev Module，单文件：热点 + 网页 + 逆运动学 + 模块串口）
- `task5_esp32/tcp_fallback/`：备选 TCP 版（ESP32 连热点、TCP 8080，配 `esp32_tcp_test.py` / `esp32_wasd.ps1`）
- `tools/`：C8T6 上位机脚本（`car_test.ps1` 串口测试，`car_wasd.ps1` WASD 遥控）

## 硬件

- 主控：江协 STM32F103C8T6 最小系统板（64KB Flash / 20KB RAM）
- 电机驱动：松甲四路编码器电机驱动模块（UART 115200；12V 经 KF126-5.0-2P + 拨动开关；电机口 A/B/C/D = 左前/右前/左后/右后）
- 底盘电机：JGB37-520 12V 333rpm 编码器减速电机 ×4 + 麦克纳姆轮（轮径 65mm）
- 远程控制：ESP32 开发板（30 针 DevKit + 扩展板，Arduino 板型 ESP32 Dev Module）
- 舵机：MG996R ×4，接自制 PCA9685 板（U4/U5/U8/U9 对应 CH0~CH3，I2C 地址 0x40）
- 步进：42 步进电机 + TB6600，16 细分（3200 脉冲/圈）
- 电源：外部电源 12V；舵机 6V（UBEC）；逻辑 5V；全部共地

## 引脚

| 功能 | 引脚 |
|---|---|
| 调试串口 USART1 | PA9 / PA10（115200，板载 CH340） |
| 松甲四路模块 USART3 | PB10 = TX → 模块 RX，PB11 = RX ← 模块 TX（115200） |
| 预留串口 USART2 | PA2 / PA3 |
| 舵机板 I2C1 | PB8 = SCL，PB9 = SDA（外接 4.7k 上拉） |
| 步进 STEP / DIR | PB13 / PB14（开漏输出） |
| ESP32 ↔ 松甲模块 | GPIO14(TX) → 模块 RX，GPIO13(RX) ← 模块 TX，GND ↔ GND（模块 UART 的 5V 不接） |

## 编译和烧录

1. Keil MDK 5 打开 `servo/MDK-ARM/1.uvprojx`、`stepper/MDK-ARM/1.uvprojx` 或 `task4/MDK-ARM/1.uvprojx`
2. 芯片 STM32F103C8，ARMCC V5.06，勾 Use MicroLIB
3. ST-Link 接 SWD 四根线（3V3/SWDIO/SWCLK/GND），F7 编译 → F8 下载
4. 也可以用 CubeProgrammer：`STM32_Programmer_CLI.exe -c port=SWD freq=900 mode=normal -w 1.hex -v -rst`
5. 任务 5：Arduino IDE 打开 `task5_esp32/esp32_task45.ino`，板选 ESP32 Dev Module，选 ESP32 的 COM 口上传

## 串口命令

115200、8N1、文本模式，每条以换行结尾：

- `mcS,90,90,90,90` 四个舵机角度（0~180）
- `mcK,800,200,90,90,90,90` 追加一帧动作（过渡时间、停留时间、四角度）
- `mcT,600` 统一改动作过渡时间
- `mcZ,360,30` 步进转 360°、30rpm
- `mcQ` 清空动作队列
- `mcC,0.5,0,0,90` 底盘目标速度（vx/vy/w：−1~1，向前为正；舵机回中 90）；500ms 没新帧自动归零，要连续发（间隔 100ms）
- 收到回 `OK` 或 `ERR`，动作完成回 `DONE`；底盘运行时每秒还会打印一行 `SPD a b c d mm/s OK`

## 网页遥控（任务5）

1. 烧 `task5_esp32/esp32_task45.ino` 后 ESP32 自己开热点：`MechaCar`，密码 `12345678`
2. 手机/电脑连这个热点，浏览器打开 `http://192.168.4.1`
3. 页面：底盘摇杆（上推前进 / 下拉后退 / 左右平移）、速度档 20% / 50% / 100%、自转滑条、急停（锁定/解除）、四轮实测速度（mm/s）和“驱动模块 在线”状态点
4. 电脑浏览器还可以用键盘：W/S 前进后退、A/D 平移、Q/E 左转/右转、空格立刻停车
5. 网页 400ms 没发指令（关网页/断网）→ 四轮自动归零

## 接线注意

- 舵机板 I2C 需要外部 4.7k 上拉到 3.3V
- TB6600 用共阳接法：PUL+/DIR+/ENA+ 接 5V，ENA 悬空；PUL−/DIR− 接 PB13/PB14（开漏，推挽 3.3V 关不断光耦）
- 信号 5V 的地、TB6600 的 GND、主控 GND、12V 负极要共地
- 松甲模块 UART 的 4P 座只接 RX、TX、GND 三根（5V 不接），主控与模块要共地
- ESP32 的 D14 → 模块 RX、D13 → 模块 TX、GND → 模块 GND；ESP32 用 USB 5V 供电
