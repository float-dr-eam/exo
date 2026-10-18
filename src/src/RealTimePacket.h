#ifndef REAL_TIME_PACKET_H
#define REAL_TIME_PACKET_H

#include <stdint.h>
#include <stddef.h>
#include <math.h>

namespace real_time_packet
{
    constexpr uint8_t register_id = 2;
    constexpr uint8_t max_samples = 13;
    constexpr size_t max_bytes = 2 + 2 * max_samples;

    // Header: register ID, sample count (not byte count). Payload: signed
    // int16 little endian, fixed point x100. Both boards must use this format.
    inline size_t pack(const float* values, uint8_t count, uint8_t* bytes)
    {
        if (!count || count > max_samples)
            return 0;
        bytes[0] = register_id;
        bytes[1] = count;
        for (uint8_t i = 0; i < count; ++i)
        {
            const float scaled = roundf(values[i] * 100.0f);
            if (!isfinite(scaled) || scaled < -32768.0f || scaled > 32767.0f)
                return 0;
            const uint16_t raw = uint16_t(int16_t(scaled));
            bytes[2 + 2 * i] = uint8_t(raw);
            bytes[3 + 2 * i] = uint8_t(raw >> 8);
        }
        return 2 + 2 * count;
    }

    inline bool unpack(const uint8_t* bytes, size_t length, float* values, uint8_t& count)
    {
        if (length < 4 || length > max_bytes || bytes[0] != register_id)
            return false;
        const uint8_t n = bytes[1];
        if (!n || n > max_samples || length != size_t(2 + 2 * n))
            return false;
        for (uint8_t i = 0; i < n; ++i)
        {
            const uint32_t raw = uint32_t(bytes[2 + 2 * i]) | (uint32_t(bytes[3 + 2 * i]) << 8);
            const int32_t signed_value = raw < 32768 ? int32_t(raw) : int32_t(raw) - 65536;
            values[i] = signed_value / 100.0f;
        }
        for (uint8_t i = n; i < max_samples; ++i)
            values[i] = 0.0f;
        count = n;
        return true;
    }
}
#endif
