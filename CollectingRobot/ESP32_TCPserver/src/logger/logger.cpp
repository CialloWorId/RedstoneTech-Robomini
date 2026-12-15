#include "Arduino.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/idf_additions.h"
#include "freertos/task.h"
#include "logger.h"

QueueHandle_t LogQueueHandle;

Logger::Logger(const char *source, logLevel level)
{
    if (!LOG_ENABLE)
    {
        return;
    }

    const char *levelStr = "Unknown";
    switch (level)
    {
    case logLevel::Debug:
        levelStr = "Debug";
        break;
    case logLevel::Info:
        levelStr = "Info";
        break;
    case logLevel::Warn:
        levelStr = "Warn";
        break;
    case logLevel::Error:
        levelStr = "Error";
        break;
    }

    unsigned long ms = millis();
    unsigned long hours = (ms / 3600000UL) % 24UL;
    unsigned long minutes = (ms / 60000UL) % 60UL;
    unsigned long seconds = (ms / 1000UL) % 60UL;
    unsigned long millisPart = ms % 1000UL;

    snprintf(logstr, LOG_SINGLE_SIZE, "[%02lu:%02lu:%02lu.%03lu] [%s] [%s] >> ",
             hours, minutes, seconds, millisPart,
             source, levelStr);
}

Logger::~Logger()
{
    if (!LOG_ENABLE)
    {
        return;
    }

    if (LogQueueHandle == nullptr)
    {
        return;
    }

    append("\n", 1);
    xQueueSend(LogQueueHandle, logstr, 0);
}

Logger Logger::log(const char *source, logLevel level)
{
    return Logger(source, level);
}

void Logger::append(const char *str, size_t n)
{
    if (str == nullptr || n == 0)
    {
        return;
    }

    size_t used = strlen(logstr);
    if (used >= LOG_SINGLE_SIZE - 1)
    {
        return;
    }

    size_t available = LOG_SINGLE_SIZE - 1 - used;
    if (n > available)
    {
        n = available;
    }

    memmove(logstr + used, str, n);
    used += n;
    logstr[used] = '\0';
}

void LogTask(void *argument)
{
    char buf[LOG_SINGLE_SIZE];

    for (;;)
    {
        if (LogQueueHandle == nullptr)
        {
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }

        if (xQueueReceive(LogQueueHandle, buf, portMAX_DELAY) == pdTRUE)
        {
            size_t len = strlen(buf);
            if (len > 0)
            {
                LOG_SERIAL.write(reinterpret_cast<const uint8_t *>(buf), len);
            }
        }
    }
}

bool Logger::Init()
{
    // 关闭日志默认初始成功
    if (!LOG_ENABLE)
    {
        return true;
    }

    LOG_SERIAL.begin(LOG_BAUD);

    LogQueueHandle = xQueueCreate(LOG_QUEUE_DEPTH, LOG_SINGLE_SIZE);
    if (LogQueueHandle == nullptr)
    {
        return false;
    }

    BaseType_t result = xTaskCreatePinnedToCore(LogTask, "Log", 4096, nullptr, 2, nullptr, 1);
    return result == pdPASS;
}