#ifndef __NET_H__
#define __NET_H__

#include <stdint.h>
#include "WiFi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "src/init/config.h"

struct LinkPacket
{
    uint8_t len;
    uint8_t data[PROTOCOL_MAX_DATA];
};

extern TaskHandle_t TaskHandle_LED;
extern WiFiClient client;
extern QueueHandle_t rxQueue;
extern QueueHandle_t txQueue;
extern volatile bool tcp_connected;

bool transport_send_data(const uint8_t *data, uint8_t len);

void LEDTask(void *argument);
void NetManagerTask(void *argument);
void TransportTask(void *argument);

#endif
