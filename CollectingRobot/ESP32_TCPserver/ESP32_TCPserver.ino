#include "src/init/init.h"
#include "src/init/config.h"
#include "src/logger/logger.h"

void setup()
{
  // 提前初始化日志打印
  if (!Logger::Init())
  {
    LOG_SERIAL.printf("[setup] Logger初始化失败, 10s后自动重启\n");
    delay(10000);
    ESP.restart();
  }

  // 创建优先级高于所有任务的初始化任务，防止任务创建过程中被打断
  if (xTaskCreatePinnedToCore(InitTask, "Init", 8192, NULL, 7, NULL, 1) != pdPASS)
  {
    // 创建失败自动重启
    Logger::log("setup", logLevel::Error) << "任务Init创建失败, 10s后自动重启";
    delay(10000);
    ESP.restart();
  }
}

void loop()
{
  vTaskDelete(NULL);
}