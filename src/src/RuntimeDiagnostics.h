#ifndef RUNTIME_DIAGNOSTICS_H
#define RUNTIME_DIAGNOSTICS_H
#include "Arduino.h"
#include "Config.h"
#include <stdio.h>
#include <stdarg.h>
#include <string.h>
#if defined(ARDUINO_ARDUINO_NANO33BLE)
#include "USB/PluggableUSBSerial.h"
#endif

namespace runtime_diagnostics
{
    // Best effort USB logging. A closed/full serial monitor must not stall
    // control or BLE servicing. Independent of the general logging level.
    inline void print(const char* format, ...)
    {
        #if RUNTIME_DIAGNOSTICS
        char buffer[192];
        va_list args;
        va_start(args, format);
        const int count = vsnprintf(buffer, sizeof(buffer), format, args);
        va_end(args);
        if (count <= 0 || count >= int(sizeof(buffer)))
            return;
        #if defined(ARDUINO_ARDUINO_NANO33BLE)
        // Nano Serial is a UART wrapper. Reach the existing USB object to use
        // its nonblocking send API instead of the wrapper's blocking write.
        if (!_SerialUSB.connected())
            return;
        uint32_t actual = 0;
        _SerialUSB.send_nb(reinterpret_cast<uint8_t*>(buffer), uint32_t(count), &actual);
        #elif defined(ARDUINO_TEENSY36) || defined(ARDUINO_TEENSY41)
        if (Serial && Serial.availableForWrite() >= count)
            Serial.write(reinterpret_cast<const uint8_t*>(buffer), count);
        #endif
        #endif
    }
}
#endif
