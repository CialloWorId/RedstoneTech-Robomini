#硬件c8t6测试


##自制舵机驱动板（i2c）驱动四个舵机测试（有S型速度曲线）
演示视频链接：https://www.bilibili.com/video/BV194yNzNE9H/


##42步进电机（有用来校准的磁编码器）测试
演示视频链接：https://www.bilibili.com/video/BV1FdC9z2E5T/

## 代码

- `1_stepper/`：C8T6 自写 HAL 固件（最新完整版）——舵机角度 + 动作队列 + ESP32 摇杆 + 步进电机 mcZ
- `1_test/`：舵机 + 串口 + 摇杆版本（不含步进）
