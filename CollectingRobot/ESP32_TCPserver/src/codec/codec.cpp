#include "codec.h"

#include <string.h>

Codec::Codec()
    : len_(0)
{
    memset(buffer_, 0, sizeof(buffer_));
}

void Codec::reset()
{
    len_ = 0;
}

uint16_t Codec::crc16(const uint8_t *data, size_t len)
{
    uint16_t crc = 0xFFFF;

    for (size_t i = 0; i < len; ++i)
    {
        crc ^= data[i];
        for (int bit = 0; bit < 8; ++bit)
        {
            if (crc & 0x0001)
            {
                crc = static_cast<uint16_t>((crc >> 1) ^ 0xA001);
            }
            else
            {
                crc >>= 1;
            }
        }
    }

    return crc;
}

size_t Codec::encode(const uint8_t *data, uint8_t len,
                     uint8_t *out, size_t capacity)
{
    if (data == nullptr || out == nullptr || len > MAX_DATA)
    {
        return 0;
    }

    size_t frameLen = 3 + static_cast<size_t>(len) + 2;
    if (capacity < frameLen)
    {
        return 0;
    }

    out[0] = FRAME_HEADER_0;
    out[1] = FRAME_HEADER_1;
    out[2] = len;
    if (len > 0)
    {
        memcpy(out + 3, data, len);
    }

    uint16_t crc = crc16(out, 3 + static_cast<size_t>(len));
    out[3 + len] = static_cast<uint8_t>(crc & 0xFF);
    out[4 + len] = static_cast<uint8_t>((crc >> 8) & 0xFF);

    return frameLen;
}

size_t Codec::decode(const uint8_t *in, size_t inLen,
                     DataHandler onData, void *ctx)
{
    if (in == nullptr || inLen == 0 || onData == nullptr)
    {
        return 0;
    }

    if (inLen > RX_BUFFER_SIZE)
    {
        len_ = 0;
        return 0;
    }
    if (len_ + inLen > RX_BUFFER_SIZE)
    {
        len_ = 0;
    }

    memcpy(buffer_ + len_, in, inLen);
    len_ += inLen;

    size_t frames = 0;
    size_t pos = 0;

    while (pos < len_)
    {
        // 1. 查找帧头 'm' 'c'
        size_t i = pos;
        while (i + 1 < len_ &&
               !(buffer_[i] == FRAME_HEADER_0 &&
                 buffer_[i + 1] == FRAME_HEADER_1))
        {
            ++i;
        }

        if (i + 1 >= len_)
        {
            // 没有完整帧头；如果最后一个字节是 'm'，保留等待下一字节
            if (len_ > 0 && buffer_[len_ - 1] == FRAME_HEADER_0)
            {
                pos = len_ - 1;
            }
            else
            {
                pos = len_;
            }
            break;
        }
        pos = i;

        // 2. 需要 'm' 'c' + LEN
        if (len_ - pos < 3)
        {
            break;
        }

        uint8_t dataLen = buffer_[pos + 2];
        if (dataLen > MAX_DATA)
        {
            ++pos;
            continue;
        }

        // 3. 需要完整一帧
        size_t frameLen = 3 + static_cast<size_t>(dataLen) + 2;
        if (len_ - pos < frameLen)
        {
            break;
        }

        // 4. CRC16 校验
        uint16_t calc = crc16(buffer_ + pos, 3 + static_cast<size_t>(dataLen));
        uint16_t recv = static_cast<uint16_t>(buffer_[pos + 3 + dataLen]) |
                        (static_cast<uint16_t>(buffer_[pos + 3 + dataLen + 1]) << 8);

        if (calc == recv)
        {
            onData(buffer_ + pos + 3, dataLen, ctx);
            ++frames;
            pos += frameLen;
        }
        else
        {
            ++pos;
        }
    }

    // 5. 剩余未消费字节移到缓冲区开头
    if (pos > 0)
    {
        size_t remain = len_ - pos;
        if (remain > 0)
        {
            memmove(buffer_, buffer_ + pos, remain);
        }
        len_ = remain;
    }

    return frames;
}
