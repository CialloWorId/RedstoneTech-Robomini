# 硬件c8t6测试



## 自制舵机驱动板（i2c）驱动四个舵机测试（有S型速度曲线）
演示视频链接：https://www.bilibili.com/video/BV194yNzNE9H/



## 42步进电机（有用来校准的磁编码器）测试
演示视频链接：https://www.bilibili.com/video/BV1FdC9z2E5T/

## 代码

- `stepper/`：四路舵机 + 步进电机的代码
- `servo/`：四路舵机的代码，没加步进

## 硬件

- 主控：江协 STM32F103C8T6 最小系统板（64KB Flash / 20KB RAM）
- 舵机：MG996R ×4，接自制 PCA9685 板（U4/U5/U8/U9 对应 CH0~CH3，I2C 地址 0x40）
- 步进：42 步进电机 + TB6600，16 细分（3200 脉冲/圈）
- 电源：3S 电池 12V；舵机 6V（UBEC）；逻辑 5V；全部共地

## 引脚

| 功能 | 引脚 |
|---|---|
| 调试串口 USART1 | PA9 / PA10（115200） |
| ESP32 串口 USART2 | PA2 / PA3 |
| 舵机板 I2C1 | PB8 = SCL，PB9 = SDA（外接 4.7k 上拉） |
| 四路电机 PWM | PA6 / PA7 / PB0 / PB1（TIM3，20kHz） |
| 四路电机方向 | PB12/PB13、PB14/PB15、PB3/PB4、PB5/PB2 |
| 编码器 FL / FR | PA0/PA1、PB6/PB7（TIM2 / TIM4） |
| 编码器 RL / RR | PA4/PA5、PA8/PA11（EXTI） |
| 步进 STEP / DIR | PB13 / PB14（开漏输出） |

## 编译和烧录

1. Keil MDK 5 打开 `servo/MDK-ARM/1.uvprojx` 或 `stepper/MDK-ARM/1.uvprojx`
2. 芯片 STM32F103C8，ARMCC V5.06，勾 Use MicroLIB
3. ST-Link 接 SWD 四根线（3V3/SWDIO/SWCLK/GND），F7 编译 → F8 下载
4. 也可以用 CubeProgrammer：`STM32_Programmer_CLI.exe -c port=SWD freq=900 mode=normal -w 1.hex -v -rst`

## 串口命令

115200、8N1、文本模式，每条以换行结尾：

- `mcS,90,90,90,90` 四个舵机角度（0~180）
- `mcK,800,200,90,90,90,90` 追加一帧动作（过渡时间、停留时间、四角度）
- `mcT,600` 统一改动作过渡时间
- `mcZ,360,30` 步进转 360°、30rpm
- `mcQ` 清空动作队列
- 收到回 `OK` 或 `ERR`，动作完成回 `DONE`

## 接线注意

- 舵机板 I2C 需要外部 4.7k 上拉到 3.3V
- TB6600 用共阳接法：PUL+/DIR+/ENA+ 接 5V，ENA 悬空；PUL−/DIR− 接 PB13/PB14（开漏，推挽 3.3V 关不断光耦）
- 信号 5V 的地、TB6600 的 GND、主控 GND、12V 负极要共地
