#ifndef CODEC_H_
#define CODEC_H_

#include <stdint.h>
#include <stddef.h>
#include "src/init/config.h"

/*
 * 通信帧格式：
 *   'm' 'c' | LEN(1B) | DATA(LEN B) | CRC16(2B, 低字节在前)
 *
 * - 帧头：0x6D 0x63
 * - LEN 只计算 DATA 字节数，DATA 最大 MAX_DATA
 * - CRC16/MODBUS（多项式 0xA001，初值 0xFFFF）
 *   覆盖范围：'m' + 'c' + LEN + DATA，共 3 + LEN 字节
 */
class Codec
{
public:
    // 解析出一帧完整 DATA 时的回调，data 只在回调期间有效
    using DataHandler = void (*)(const uint8_t *data, uint8_t len, void *ctx);

    static constexpr uint8_t FRAME_HEADER_0 = 0x6D; // 'm'
    static constexpr uint8_t FRAME_HEADER_1 = 0x63; // 'c'
    static constexpr size_t MAX_DATA = PROTOCOL_MAX_DATA;
    static constexpr size_t FRAME_OVERHEAD = 5; // 帧格式固定：'mc'(2) + LEN(1) + CRC16(2)
    static constexpr size_t MAX_FRAME = MAX_DATA + FRAME_OVERHEAD;
    static constexpr size_t RX_BUFFER_SIZE = CODEC_RX_BUFFER_SIZE;

    Codec();

    // 清空解包状态（新连接/断开时调用）
    void reset();

    // 封包：把 DATA 封装成完整帧写入 out
    // 返回写入的总字节数，失败（len 非法、容量不足）返回 0
    static size_t encode(const uint8_t *data, uint8_t len,
                         uint8_t *out, size_t capacity);

    // 解包：喂入任意长度的字节流，每解析出一帧完整 DATA 调用一次 onData
    // 返回本次解析出的帧数
    size_t decode(const uint8_t *in, size_t inLen,
                  DataHandler onData, void *ctx);

    // CRC16/MODBUS
    static uint16_t crc16(const uint8_t *data, size_t len);

private:
    uint8_t buffer_[RX_BUFFER_SIZE];
    size_t len_;
};

#endif
