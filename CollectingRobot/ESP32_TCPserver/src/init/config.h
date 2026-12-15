#ifndef __CONFIG_H__
#define __CONFIG_H__

/* 指示灯引脚配置 */
#define PIN_LED         2

/* 日志输出配置 */
#define LOG_ENABLE      true
#define LOG_SERIAL      Serial
#define LOG_BAUD        115200
#define LOG_SINGLE_SIZE 128
#define LOG_QUEUE_DEPTH 16

/* 网络连接配置 */
#define WIFI_SSID       "HUAWEI MateBookFold"
#define WIFI_PASS       "0d000721"
#define MDNS_NAME       "collecting-robot"
#define TCP_PORT        8080
#define TIMEOUT         30000

/* 数据收发与缓冲区配置（追加） */
#define PROTOCOL_MAX_DATA        64                         // 单条消息 DATA 最大长度
#define CODEC_RX_BUFFER_SIZE     512                        // 解包器半包/粘包缓冲大小
#define LINK_PACKET_SIZE         (1 + PROTOCOL_MAX_DATA)    // 队列数据单元：len(1B) + data[]
#define RX_QUEUE_DEPTH           8                          // Transport -> Control 队列深度
#define TX_QUEUE_DEPTH           4                          // Control -> Transport 队列深度
#define TRANSPORT_RX_BUFFER_SIZE 256                        // 单次从 socket 读取的缓冲大小
#define TRANSPORT_TX_BUFFER_SIZE (PROTOCOL_MAX_DATA + 5)    // 编码帧缓冲，帧格式固定 2+1+LEN+2

#endif