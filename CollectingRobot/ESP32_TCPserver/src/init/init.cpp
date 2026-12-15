#include "Arduino.h"
#include "WiFi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/idf_additions.h"

#include "config.h"
#include "src/net/net.h"
#include "src/control/control.h"
#include "src/logger/logger.h"
#include "src/codec/codec.h"

void TaskCreateChecked(TaskFunction_t taskCode, const char *name, uint32_t stackDepth,
                       UBaseType_t priority, TaskHandle_t *handle)
{
    BaseType_t result = xTaskCreatePinnedToCore(taskCode, name, stackDepth, NULL, priority, handle, 1);

    // 判断任务是否创建成功
    if (result == pdPASS)
    {
        Logger::log("Init", logLevel::Info) << "任务" << name << "创建成功";
    }
    else
    {
        // 创建失败自动重启
        Logger::log("Init", logLevel::Error) << "任务" << name << "创建失败, 10s后自动重启";
        delay(10000);
        ESP.restart();
    }
}

void InitTask(void *argument)
{
    Logger::log("Init", logLevel::Info) << "任务Init创建成功";

    pinMode(PIN_LED, OUTPUT);

    WiFi.persistent(false);      // 不把 SSID/密码写进 flash，减少磨损
    WiFi.mode(WIFI_STA);         // 设置WiFi模式：连路由器
    WiFi.setSleep(false);        // 关闭睡眠减少延迟
    WiFi.setAutoReconnect(true); // 掉线后自动重连
    WiFi.begin(WIFI_SSID, WIFI_PASS);

    // 创建TCP通信缓冲队列
    rxQueue = xQueueCreate(RX_QUEUE_DEPTH, sizeof(LinkPacket));
    txQueue = xQueueCreate(TX_QUEUE_DEPTH, sizeof(LinkPacket));
    if (rxQueue == nullptr || txQueue == nullptr)
    {
        Logger::log("Init", logLevel::Error) << "TCP通信队列创建失败, 10s后自动重启";
        delay(10000);
        ESP.restart();
    }

    // 创建FreeRTOS任务
    TaskCreateChecked(LEDTask, "LED", 2048, 1, &TaskHandle_LED);
    TaskCreateChecked(NetManagerTask, "NetManager", 4096, 5, NULL);
    TaskCreateChecked(TransportTask, "Transport", 6144, 5, NULL);
    TaskCreateChecked(ControlTask, "Control", 6144, 10, NULL);

    vTaskDelete(NULL);
}