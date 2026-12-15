#include "Arduino.h"
#include "src/init/config.h"
#include "src/net/net.h"

void ControlTask(void *argument)
{
    LinkPacket pkt;

    for (;;)
    {
        if (xQueueReceive(rxQueue, &pkt, pdMS_TO_TICKS(20)) == pdTRUE)
        {
            // 调试口打印收到的 DATA
            LOG_SERIAL.print("RX DATA: ");
            for (uint8_t i = 0; i < pkt.len; ++i)
            {
                LOG_SERIAL.printf("%02X ", pkt.data[i]);
            }
            LOG_SERIAL.println();

            // 通过 TCP 回传相同的 DATA（Transport 会重新封装成 mc 帧）
            transport_send_data(pkt.data, pkt.len);
        }
    }
}
