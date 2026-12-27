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

    inline bool fits_fixed_point(float value)
    {
        const float scaled = roundf(value * 100.0f);
        return isfinite(scaled) && scaled >= -32768.0f && scaled <= 32767.0f;
    }

    // 双髋切回使用 FSR 的策略时，未标定的 ADC 原值可能超出 int16×0.01。
    // 只在上报副本中将该路标为未提供，保留力矩、状态以及控制器实际读取的传感器值。
    inline uint16_t mark_unavailable_hip_fsr(float* values)
    {
        uint16_t mask = 0;
        const uint8_t channels[] = {5, 7, 8, 9};
        for (uint8_t i : channels) {
            if (!fits_fixed_point(values[i])) {
                mask |= 1u << i;
                values[i] = -1.0f;
            }
        }
        return mask;
    }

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
            if (!fits_fixed_point(values[i]))
                return 0;
            const uint16_t raw = uint16_t(int16_t(roundf(values[i] * 100.0f)));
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
