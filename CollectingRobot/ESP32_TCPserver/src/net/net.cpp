#include "Arduino.h"
#include "WiFi.h"
#include "ESPmDNS.h"
#include "src/init/config.h"
#include "src/logger/logger.h"

TaskHandle_t TaskHandle_LED;
volatile bool wifi_connected = false;
volatile bool tcp_connected = false;
WiFiServer server(TCP_PORT);
WiFiClient client;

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

    Logger::log("NetManager", logLevel::Info) << "WiFi连接中";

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

                Logger::log("NetManager", logLevel::Warn) << SSID << "连接已断开";
                Logger::log("NetManager", logLevel::Info) << "WiFi重连中";
            }

            // 连接超时：强制重启 WiFi 模块
            if (millis() - connect_start > TIMEOUT)
            {
                connect_start = millis();
                Logger::log("NetManager", logLevel::Warn) << "WiFi连接超时, 强制重启 WiFi 模块";
                Logger::log("NetManager", logLevel::Info) << "WiFi连接中...";
                WiFi.disconnect(true);
                WiFi.begin(SSID, PASS);
            }
        }
        else
        {
            // WiFi 已连接
            if (!wifi_connected)
            {
                // 从“未连接”变为“已连接”，初始化网络服务
                wifi_connected = true;
                Logger::log("NetManager", logLevel::Info) << SSID << "已连接";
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

                // decoder.reset();
                // 清空 rxQueue / txQueue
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

            // decoder.reset();
            // 清空 rxQueue / txQueue
            // 通知 Control 停车

            Logger::log("Transport", logLevel::Warn) << "TCP客户端已断开";
            if (TaskHandle_LED != NULL)
            {
                xTaskNotifyGive(TaskHandle_LED);
            }
        }

        WiFiClient newClient = server.available();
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
                // decoder.reset();
                // 清空 rxQueue / txQueue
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

            // 新会话重新开始：
            // decoder.reset();
            // 清空 rxQueue / txQueue

            if (TaskHandle_LED != NULL)
            {
                xTaskNotifyGive(TaskHandle_LED);
            }
        }

        // 10ms周期轮询
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}