# ESP32_TCPserver

基于 ESP32 的搬运机器人 TCP 服务端固件（Arduino 框架）。当前已完成基础运行框架、日志系统、WiFi/TCP 网络管理、自定义帧编解码、任务间队列通信，以及用于联调的 Control 回显测试链路；电机、舵机、步进电机等硬件驱动尚未实现。

## 目录结构

```text
ESP32_TCPserver/
├─ ESP32_TCPserver.ino          程序入口：初始化日志并创建 InitTask
└─ src/
   ├─ init/
   │  ├─ config.h               全部配置宏（引脚、日志、WiFi、协议缓冲与队列）
   │  ├─ init.h
   │  └─ init.cpp               初始化 WiFi、创建通信队列和 FreeRTOS 任务
   ├─ logger/
   │  ├─ logger.h               流式日志接口 Logger::log(...) << ...
   │  └─ logger.cpp             日志队列/任务，输出到 LOG_SERIAL
   ├─ codec/
   │  ├─ codec.h                通信帧格式常量与 Codec 接口
   │  └─ codec.cpp              封包、解包、CRC16/MODBUS 实现
   ├─ net/
   │  ├─ net.h                  LinkPacket、rxQueue/txQueue、发送接口声明
   │  └─ net.cpp                LED、NetManager（WiFi/mDNS）、Transport（TCP+编解码）
   ├─ control/
   │  ├─ control.h
   │  └─ control.cpp            目前为 TCP 收包回显测试代码
   ├─ motor/                     预留：底盘电机驱动（未实现）
   ├─ servo/                     预留：舵机/机械臂驱动（未实现）
   └─ stepper/                   预留：步进电机驱动（未实现）
```

## 当前已完成内容

### 1. 系统启动与任务架构

- `setup()` 先调用 `Logger::Init()`，失败则延时 10s 重启。
- 创建优先级为 7 的 `InitTask` 完成初始化后自删除；`loop()` 直接删除自身任务。
- 使用的 FreeRTOS 任务：

| 任务 | 栈大小 | 优先级 | 说明 |
| --- | --- | --- | --- |
| LED | 2048 | 1 | 连接状态指示灯 |
| NetManager | 4096 | 5 | WiFi 连接/重连、mDNS、TCP server 启停 |
| Transport | 6144 | 5 | TCP 收发、编解码、与队列交互 |
| Control | 6144 | 10 | 处理命令数据（当前为回显测试） |
| Log | 4096 | 2 | 从日志队列取出并写串口 |

- 所有任务都固定在 core 1 上运行。

### 2. 配置集中在 `src/init/config.h`

主要配置项：

- LED 引脚：`PIN_LED = 2`
- 日志：`LOG_ENABLE`、`LOG_SERIAL`、`LOG_BAUD = 115200`、`LOG_SINGLE_SIZE = 128`、`LOG_QUEUE_DEPTH = 16`
- WiFi/网络：`WIFI_SSID`、`WIFI_PASS`、`MDNS_NAME`、`TCP_PORT = 8080`、`TIMEOUT = 30000`
  - 注意：WiFi 账号密码宏为 `WIFI_SSID` / `WIFI_PASS`，避免与 `WiFiSTA.h` 中的 `SSID()` 冲突
- 协议与缓冲：
  - `PROTOCOL_MAX_DATA = 64`
  - `CODEC_RX_BUFFER_SIZE = 512`
  - `RX_QUEUE_DEPTH = 8`，`TX_QUEUE_DEPTH = 4`
  - `TRANSPORT_RX_BUFFER_SIZE = 256`
  - `TRANSPORT_TX_BUFFER_SIZE = 64 + 5`

### 3. 日志系统（`src/logger`）

- 流式写法：

  ```cpp
  Logger::log("Transport", logLevel::Info) << "TCP已连接, 端口: " << TCP_PORT;
  ```

- 支持字符串、字符、`bool`、整型、浮点型（保留 3 位小数）。
- 日志格式：

  ```text
  [hh:mm:ss.mmm] [source] [level] >> message
  ```

- 输出格式由 `logstr[LOG_SINGLE_SIZE]` 缓存，析构时自动追加 `\n` 并入队。
- 队列深度不足时新日志直接丢弃（`xQueueSend(..., 0)`，不阻塞）。
- `Logger::Init()` 内部完成串口初始化、日志队列创建和 `LogTask` 创建。
- `LOG_ENABLE` 为 `false` 时日志功能整体关闭，`Init()` 直接返回成功。

### 4. 通信帧协议与 Codec（`src/codec`）

固定帧格式（不可通过配置修改）：

```text
'm' 'c' | LEN(1B) | DATA(LEN B) | CRC16(2B, 低字节在前)
0x6D 0x63
```

- `LEN` 只计算 `DATA` 字节数，范围为 0 ~ 64。
- CRC 为 CRC16/MODBUS（多项式 `0xA001`，初值 `0xFFFF`），覆盖 `'m' + 'c' + LEN + DATA`，共 `3 + LEN` 字节。
- `Codec::encode()`：把 DATA 封装为完整帧，容量不足或 len 非法返回 0。
- `Codec::decode()`：支持任意长度字节流输入，处理半包、粘包、帧头搜索、LEN 越界跳过、CRC 失败重同步（每次前进 1 字节），每解出一帧调用一次回调。
- `Codec::reset()`：清空解包缓冲状态。
- `Codec` 只负责封包/解包与 CRC，不解析业务命令。

示例：DATA 为 `10 01 02` 时，完整帧为：

```text
6D 63 03 10 01 02 4D 7E
```

### 5. 网络与传输（`src/net`）

**LED 任务**

- WiFi 未连接：LED 200ms 快速闪烁
- WiFi 已连接但无 TCP 客户端：LED 400ms 慢速闪烁
- WiFi 和 TCP 均已连接：LED 常亮
- 状态切换时由 `NetManager` / `Transport` 通过任务通知立即唤醒刷新

**NetManager 任务**

- 初始化时配置 STA 模式、关闭 WiFi 睡眠、开启自动重连。
- 周期性检查 WiFi 状态并输出日志，连接成功后启动 mDNS（`collecting-robot.local`）和 TCP Server。
- WiFi 断开时清理 `wifi_connected`、结束 server 和 mDNS，并通知 LED。
- WiFi 连接超过 `TIMEOUT`（30s）未成功时，断开并重新调用 `WiFi.begin()`。

**Transport 任务**

- 使用 `Codec` 和 `rxScratch[256]`、`txFrame[69]` 完成 TCP 字节流与 `LinkPacket` 之间转换。
- 接收：`client.read()` → `codec.decode()` → 回调 `onCodecData()` 把 DATA 拷贝成 `LinkPacket` 投入 `rxQueue`。
- 发送：`transport_send_data()` 把 DATA 放入 `txQueue`；Transport 取出后用 `Codec::encode()` 封帧并 `client.write()`。
- 已有客户端时新连接优先，踢掉旧连接；连接建立/断开/WiFi 断开/发送失败时调用 `resetSession()`：
  - `codec.reset()`
  - `xQueueReset(rxQueue)`、`xQueueReset(txQueue)`
- 队列满时丢弃最旧的一条数据，保留最新数据。
- 写 socket 失败时主动断开并清理会话。
- 目前 `NetManagerTask` 中仍调用 `server.end()` / `server.begin()`，`TransportTask` 中调用 `server.accept()` 处理客户端接入。

**任务间数据包**

```cpp
struct LinkPacket
{
    uint8_t len;
    uint8_t data[PROTOCOL_MAX_DATA];
};
```

- `rxQueue`：Transport → Control（深度 8）
- `txQueue`：Control → Transport（深度 4）
- 两个队列都在 `InitTask` 中创建，创建失败会延时 10s 重启。

### 6. Control 回显测试（`src/control/control.cpp`）

当前 Control 任务尚未实现正式命令解析，只做了联调回显：

```text
TCP 收到 mc 帧
  → Transport 解包
  → rxQueue
  → Control 取出 DATA
  → 串口打印 RX DATA: XX XX ...
  → transport_send_data(DATA)
  → txQueue
  → Transport 重新封成 mc 帧
  → TCP 回传
```

## 测试方法（与 Qt `TCPClientDemo` 联调）

1. 修改 `src/init/config.h` 中的 `WIFI_SSID` / `WIFI_PASS` 为实际 WiFi 信息。
2. 用 Arduino IDE 选择 ESP32 开发板并烧录，串口波特率 115200。
3. 上电后串口日志应显示 WiFi 连接成功、IP 地址、mDNS 启动成功、任务创建成功。
4. 用 Qt `TCPClientDemo` 连接 `IP:8080`（或 `collecting-robot.local:8080`）。
5. 发送区选 HEX，输入 `10 01 02` 并发送，实际线上字节为 `6D 63 03 10 01 02 4D 7E`。
6. 现象：
   - 串口输出：`RX DATA: 10 01 02`
   - TCP 客户端接收区（HEX 模式）显示：`10 01 02`
   - 若发送区选 ABC、输入 `abc` 发送，回传 DATA 为 `61 62 63`，接收区按所选 ABC/HEX 模式显示。

## 待完成部分

### 1. 正式 Control 命令解析与业务逻辑

- 将当前回显测试替换为命令 DATA 解析（命令字、参数、长度与范围校验等）。
- 根据解析结果调用电机、舵机、步进电机驱动，并通过 `transport_send_data()` 返回应答/状态。
- 未知命令、参数非法、长度不符等错误应答处理。

### 2. 硬件驱动实现

`src/motor`、`src/servo`、`src/stepper` 目前只有空头文件/空 cpp，需要先确认硬件方案后实现：

- 底盘电机（H 桥）：接口类型（PWM+DIR / UART / I2C）、引脚、调速与正反转、编码器反馈（若有）。
- 舵机/机械臂：I2C 舵机驱动板型号与地址、各关节角度范围、夹爪控制。
- 步进电机（TB6600）：脉冲/方向/使能引脚、限位开关、角度换算与运动控制。
- 各驱动器初始化需要接入 `InitTask`，引脚和参数补充到 `config.h`。

### 3. 安全与连接状态联动

- TCP 断线、新客户端替换旧客户端、WiFi 断开、发送失败时通知 Control 停车/停止执行机构（目前代码中仅留有注释）。
- 通信看门狗/心跳超时：一段时间未收到有效指令时自动停机。
- 电机/舵机/步进电机限位与范围保护。

### 4. 传输与网络细节优化

- 明确 `server` 生命周期归属：目前 `server.begin()`/`server.end()` 在 `NetManagerTask`，收发在 `TransportTask`，可按设计统一由 Transport 管理 server。
- 发送侧每次循环只取一条 `txQueue` 数据，可根据实际吞吐需求一次处理多条或连续写入。
- 视需要补充 TCP 连接超时、接收异常、队列溢出等统计或日志。
- 如需扩展日志级别过滤、颜色输出等，可在现有 Logger 上继续完善。

### 5. 联调与测试

- 在硬件确认后补充真实命令收发测试、断线重连测试、看门狗测试。
- 评估是否需要协议单元测试（目前仅通过 Qt 客户端与板端回显联调）。
