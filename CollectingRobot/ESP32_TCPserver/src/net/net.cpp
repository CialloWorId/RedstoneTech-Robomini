#include "Arduino.h"
#include "WiFi.h"
#include "ESPmDNS.h"
#include <string.h>
#include "src/init/config.h"
#include "src/logger/logger.h"
#include "src/codec/codec.h"
#include "net.h"

TaskHandle_t TaskHandle_LED;
volatile bool wifi_connected = false;
volatile bool tcp_connected = false;
WiFiServer server(TCP_PORT);
WiFiClient client;
QueueHandle_t rxQueue = nullptr;
QueueHandle_t txQueue = nullptr;

static_assert(sizeof(LinkPacket) == LINK_PACKET_SIZE, "LinkPacket size mismatch");

static Codec codec;
static uint8_t rxScratch[TRANSPORT_RX_BUFFER_SIZE];
static uint8_t txFrame[TRANSPORT_TX_BUFFER_SIZE];

static void onCodecData(const uint8_t *data, uint8_t len, void *ctx)
{
    (void)ctx;
    if (rxQueue == nullptr || len > PROTOCOL_MAX_DATA)
    {
        return;
    }

    LinkPacket pkt;
    pkt.len = len;
    if (len > 0)
    {
        memcpy(pkt.data, data, len);
    }

    if (xQueueSend(rxQueue, &pkt, 0) != pdTRUE)
    {
        LinkPacket drop;
        xQueueReceive(rxQueue, &drop, 0);
        xQueueSend(rxQueue, &pkt, 0);
    }
}

static void resetSession()
{
    codec.reset();
    if (rxQueue != nullptr)
    {
        xQueueReset(rxQueue);
    }
    if (txQueue != nullptr)
    {
        xQueueReset(txQueue);
    }
}

bool transport_send_data(const uint8_t *data, uint8_t len)
{
    if (!tcp_connected || txQueue == nullptr || data == nullptr || len > PROTOCOL_MAX_DATA)
    {
        return false;
    }

    LinkPacket pkt;
    pkt.len = len;
    if (len > 0)
    {
        memcpy(pkt.data, data, len);
    }

    if (xQueueSend(txQueue, &pkt, 0) != pdTRUE)
    {
        LinkPacket drop;
        xQueueReceive(txQueue, &drop, 0);
        if (xQueueSend(txQueue, &pkt, 0) != pdTRUE)
        {
            return false;
        }
    }
    return true;
}

void LEDTask(void *argument)
{
    uint16_t interval = 200; // LED 闪烁间隔（ms）

    for (;;)
    {
        if (!wifi_connected)
        {
            // WiFi 未连接：200ms 快速闪烁
            interval = 200;
        }
        else if (!tcp_connected)
        {
            // WiFi 已连接但 TCP 未连接：400ms 慢速闪烁
            interval = 400;
        }
        else
        {
            // WiFi 和 TCP 都已连接：LED 常亮
            digitalWrite(PIN_LED, HIGH);
            ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

            // 收到 NetManager 通知后，立即重新判断状态
            continue;
        }

        // 翻转 LED 并等待
        digitalWrite(PIN_LED, !digitalRead(PIN_LED));
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(interval));
    }
}

void NetManagerTask(void *argument)
{
    uint32_t connect_start = millis(); // WiFi 连接超时计时起点

    Logger::log("NetManager", logLevel::Info) << "WiFi连接中...";

    for (;;)
    {
        // 检查WiFi 连接状态
        if (WiFi.status() != WL_CONNECTED)
        {
            // WiFi 断开（或尚未连接）
            if (wifi_connected)
            {
                // 从“已连接”变为“断开”，清理状态
                wifi_connected = false;
                connect_start = millis();
                server.end();
                MDNS.end();

                // 通知 LED 任务恢复闪烁指示
                if (TaskHandle_LED != NULL)
                {
                    xTaskNotifyGive(TaskHandle_LED);
                }

                Logger::log("NetManager", logLevel::Warn) << WIFI_SSID << "连接已断开";
                Logger::log("NetManager", logLevel::Info) << "WiFi重连中...";
            }

            // 连接超时：强制重启 WiFi 模块
            if (millis() - connect_start > TIMEOUT)
            {
                connect_start = millis();
                Logger::log("NetManager", logLevel::Warn) << "WiFi连接超时, 强制重启 WiFi 模块";
                Logger::log("NetManager", logLevel::Info) << "WiFi连接中...";
                WiFi.disconnect(true);
                WiFi.begin(WIFI_SSID, WIFI_PASS);
            }
        }
        else
        {
            // WiFi 已连接
            if (!wifi_connected)
            {
                // 从“未连接”变为“已连接”，初始化网络服务
                wifi_connected = true;
                Logger::log("NetManager", logLevel::Info) << WIFI_SSID << "已连接";
                Logger::log("NetManager", logLevel::Info)
                    << "IP: " << WiFi.localIP().toString().c_str()
                    << ", 端口: " << TCP_PORT;

                // 通知 LED 任务改变闪烁状态
                if (TaskHandle_LED != NULL)
                {
                    xTaskNotifyGive(TaskHandle_LED);
                }

                if (MDNS.begin(MDNS_NAME))
                {
                    Logger::log("NetManager", logLevel::Info)
                        << "mDNS启动成功, 域名: " << MDNS_NAME << ".local";
                    MDNS.addService("uart", "tcp", TCP_PORT);
                }
                else
                {
                    Logger::log("NetManager", logLevel::Warn)
                        << "mDNS启动失败, 请使用IP访问";
                }

                server.begin();
            }
        }

        // 100ms周期轮询
        vTaskDelay(pdMS_TO_TICKS(100));
    }
}

void TransportTask(void *argument)
{
    for (;;)
    {
        if (!wifi_connected)
        {
            if (tcp_connected)
            {
                client.stop();
                tcp_connected = false;
                resetSession();

                // 通知 Control 停车
                if (TaskHandle_LED != NULL)
                {
                    xTaskNotifyGive(TaskHandle_LED);
                }
            }

            // 慢速轮询等待WiFi重连
            vTaskDelay(pdMS_TO_TICKS(50));
            continue;
        }

        if (tcp_connected && !client.connected())
        {
            client.stop();
            tcp_connected = false;
            resetSession();

            // 通知 Control 停车

            Logger::log("Transport", logLevel::Warn) << "TCP客户端已断开";
            if (TaskHandle_LED != NULL)
            {
                xTaskNotifyGive(TaskHandle_LED);
            }
        }

        WiFiClient newClient = server.accept();
        if (newClient)
        {
            if (tcp_connected)
            {
                // 已有客户端：新连接优先，踢掉旧连接
                Logger::log("Transport", logLevel::Info)
                    << "新客户端 " << newClient.remoteIP().toString().c_str()
                    << ":" << (unsigned)newClient.remotePort()
                    << " 替换旧客户端 " << client.remoteIP().toString().c_str()
                    << ":" << (unsigned)client.remotePort();

                client.stop();

                // 旧会话作废：
                // 通知 Control 停车，避免旧指令残留
            }
            else
            {
                Logger::log("Transport", logLevel::Info)
                    << "新客户端连入 " << newClient.remoteIP().toString().c_str()
                    << ":" << (unsigned)newClient.remotePort();
            }

            client = newClient;
            client.setNoDelay(true);
            tcp_connected = true;
            resetSession();

            if (TaskHandle_LED != NULL)
            {
                xTaskNotifyGive(TaskHandle_LED);
            }
        }

        if (tcp_connected)
        {
            // 接收：读 socket -> 解包 -> 回调入 rxQueue
            if (client.available() > 0)
            {
                int avail = client.available();
                int readLen = avail > static_cast<int>(sizeof(rxScratch))
                                  ? static_cast<int>(sizeof(rxScratch))
                                  : avail;
                int n = client.read(rxScratch, readLen);
                if (n > 0)
                {
                    codec.decode(rxScratch, static_cast<size_t>(n),
                                 onCodecData, nullptr);
                }
            }

            // 发送：从 txQueue 取 DATA -> 编码 -> 写 socket
            LinkPacket txPkt;
            if (txQueue != nullptr && xQueueReceive(txQueue, &txPkt, 0) == pdTRUE)
            {
                size_t frameLen = Codec::encode(txPkt.data, txPkt.len,
                                                txFrame, sizeof(txFrame));
                if (frameLen > 0)
                {
                    size_t written = client.write(txFrame, frameLen);
                    if (written != frameLen)
                    {
                        Logger::log("Transport", logLevel::Warn)
                            << "TCP发送失败, 断开连接";
                        client.stop();
                        tcp_connected = false;
                        resetSession();
                        if (TaskHandle_LED != NULL)
                        {
                            xTaskNotifyGive(TaskHandle_LED);
                        }
                    }
                }
            }
        }

        // 10ms周期轮询
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}