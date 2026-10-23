#pragma once
// Replace only board-dependent logging and fixed-point helpers. The production
// UARTHandler.cpp/.h, message layout and SLIP pack/unpack code are compiled as-is.
#define LOGGER_H
#define Utilities_h
#include <Arduino.h>
namespace logger
{
    template <typename T> inline void print(const T&) {}
    template <typename T> inline void println(const T&) {}
    inline void println() {}
}
namespace utils
{
    inline void float_to_short_fixed_point_bytes(float value, uint8_t* bytes, int factor)
    {
        const int16_t fixed = int16_t(value * factor);
        memcpy(bytes, &fixed, sizeof(fixed));
    }
    inline void short_fixed_point_bytes_to_float(uint8_t* bytes, float* value, int factor)
    {
        int16_t fixed;
        memcpy(&fixed, bytes, sizeof(fixed));
        *value = float(fixed) / factor;
    }
}
