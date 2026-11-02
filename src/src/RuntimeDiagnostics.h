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
    // Breadcrumb 1 packs (stage << 8) | joint ID; breadcrumb 2 is millis().
    // These identify the operation entered most recently, not its root cause.
    enum class Stage : uint8_t {
        left_side = 1,
        right_side = 2,
        uart_poll = 3,
        uart_handle = 4,
        i2c_send = 5,
        control_complete = 6,
        motor_tx = 16,
        motor_rx = 17,
        motor_check = 18,
        motor_complete = 19
    };

    // Best effort USB logging. A closed/full serial monitor must not stall
    // control or BLE servicing. Independent of the general logging level.
    inline void print(const char* format, ...)
    {
        #if RUNTIME_DIAGNOSTICS
        // Skip floating-point formatting as well as writing when USB is closed
        // or has no room. A later capacity check still covers the full line.
        #if defined(ARDUINO_ARDUINO_NANO33BLE)
        if (!_SerialUSB.connected())
            return;
        #elif defined(ARDUINO_TEENSY36) || defined(ARDUINO_TEENSY41)
        if (!Serial || Serial.availableForWrite() <= 0)
            return;
        #else
        return;
        #endif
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
        uint32_t actual = 0;
        _SerialUSB.send_nb(reinterpret_cast<uint8_t*>(buffer), uint32_t(count), &actual);
        #elif defined(ARDUINO_TEENSY36) || defined(ARDUINO_TEENSY41)
        if (Serial && Serial.availableForWrite() >= count)
            Serial.write(reinterpret_cast<const uint8_t*>(buffer), count);
        #endif
        #else
        (void)format;
        #endif
    }

    #if RUNTIME_DIAGNOSTICS && defined(ARDUINO_TEENSY41)
    namespace detail
    {
        struct FlowState {
            bool previous_enabled = false;
            bool trace_pass = false;
        };

        inline FlowState& flow_state()
        {
            static FlowState state;
            return state;
        }

        inline const char* stage_name(Stage stage)
        {
            switch (stage) {
                case Stage::left_side: return "left_side";
                case Stage::right_side: return "right_side";
                case Stage::uart_poll: return "uart_poll";
                case Stage::uart_handle: return "uart_handle";
                case Stage::i2c_send: return "i2c_send";
                case Stage::control_complete: return "complete";
                case Stage::motor_tx: return "motor_tx";
                case Stage::motor_rx: return "motor_rx";
                case Stage::motor_check: return "motor_check";
                case Stage::motor_complete: return "motor_complete";
            }
            return "unknown";
        }

        // Capture before any new breadcrumbs overwrite the previous fault's
        // context. Print consumes CrashReport, so retain its text until USB opens.
        class CrashBuffer : public Print {
        public:
            using Print::write;
            size_t write(uint8_t value) override
            {
                if (length < sizeof(bytes)) bytes[length++] = value;
                else truncated = true;
                return 1;
            }
            size_t write(const uint8_t* data, size_t count) override
            {
                const size_t room = sizeof(bytes) - length;
                const size_t stored = count < room ? count : room;
                memcpy(bytes + length, data, stored);
                length += stored;
                if (stored != count) truncated = true;
                return count;
            }
            uint8_t bytes[1536] = {};
            size_t length = 0;
            size_t sent = 0;
            bool captured = false;
            bool truncated = false;
        };

        inline CrashBuffer& crash_buffer()
        {
            static CrashBuffer buffer;
            return buffer;
        }
    }

    inline void capture_crash_report()
    {
        auto& buffer = detail::crash_buffer();
        if (buffer.captured) return;
        buffer.captured = true;
        if (!CrashReport) return;
        buffer.println("[CRASH] Saved Teensy crash report:");
        CrashReport.printTo(buffer);
        if (buffer.truncated) {
            const char marker[] = "\n[CRASH] report truncated\n";
            memcpy(buffer.bytes + sizeof(buffer.bytes) - (sizeof(marker) - 1),
                   marker, sizeof(marker) - 1);
        }
    }

    inline void drain_crash_report()
    {
        auto& buffer = detail::crash_buffer();
        if (buffer.sent == buffer.length || !Serial) return;
        const int available = Serial.availableForWrite();
        if (available <= 0) return;
        size_t count = buffer.length - buffer.sent;
        if (count > 64) count = 64;
        if (count > size_t(available)) count = size_t(available);
        buffer.sent += Serial.write(buffer.bytes + buffer.sent, count);
    }

    inline void begin_control_pass(bool enabled)
    {
        auto& state = detail::flow_state();
        state.trace_pass = enabled && !state.previous_enabled;
        state.previous_enabled = enabled;
    }

    inline void stage(Stage value, uint8_t joint = 0)
    {
        const uint32_t now = millis();
        CrashReport.breadcrumb(1, (uint32_t(value) << 8) | joint);
        CrashReport.breadcrumb(2, now);
        if (detail::flow_state().trace_pass)
            print("[FLOW] stage=%u(%s) joint=%u ms=%lu\n", uint8_t(value),
                  detail::stage_name(value), joint, (unsigned long)now);
    }

    inline void end_control_pass()
    {
        detail::flow_state().trace_pass = false;
    }
    #else
    inline void capture_crash_report() {}
    inline void drain_crash_report() {}
    inline void begin_control_pass(bool) {}
    inline void stage(Stage, uint8_t = 0) {}
    inline void end_control_pass() {}
    #endif
}
#endif
