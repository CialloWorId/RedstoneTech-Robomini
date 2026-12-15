#ifndef __CONFIG_H__
#define __CONFIG_H__

/* 指示灯引脚配置 */
#define PIN_LED     2

/* 日志输出配置 */
#define LOG_ENABLE      true
#define LOG_SERIAL      Serial
#define LOG_BAUD        115200
#define LOG_SIZE        128
#define LOG_QUEUE_DEPTH 16

/* 网络连接配置 */
#define SSID        "HUAWEI MateBookFold"
#define PASS        "0d000721"
#define MDNS_NAME   "collecting-robot"
#define TCP_PORT    8080
#define TIMEOUT     30000

#endif