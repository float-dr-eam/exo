#include "RealTimeI2C.h"
#include "RuntimeDiagnostics.h"
#include "Config.h"
#include "Logger.h"
#include <Wire.h>
#include <string.h>
#if defined(ARDUINO_TEENSY41) && REAL_TIME_I2C_ASYNC
#include <imx_rt1060/imx_rt1060_i2c_driver.h>
#define RT_ASYNC_HOST 1
#if BOARD_VERSION == AK_Board_V0_3
#define RT_MASTER Master1
#else
#define RT_MASTER Master
#endif
#else
#define RT_ASYNC_HOST 0
#endif
#if defined(ARDUINO_ARDUINO_NANO33BLE)
#include <mbed.h>
#endif

#if defined(ARDUINO_TEENSY36) || defined(ARDUINO_TEENSY41)
    #define HOST 1
    #if BOARD_VERSION == AK_Board_V0_3
        #define MY_WIRE Wire1
    #else
        #define MY_WIRE Wire
    #endif
#elif defined(ARDUINO_ARDUINO_NANO33BLE)
    #define HOST 0
    #define MY_WIRE Wire
#endif

#define RT_I2C_ADDR 0x02
static bool new_bytes = false;
static uint8_t received_bytes = 0;
static uint8_t byte_buffer[real_time_packet::max_bytes] = {0};
static real_time_i2c::Stats transport_stats;
#if HOST
static bool host_initialized = false;
static bool recovery_pending = false;
static uint32_t last_failure_ms = 0;
static constexpr uint32_t recovery_backoff_ms = 250;
#if RT_ASYNC_HOST
static uint8_t in_flight[real_time_packet::max_bytes];
static size_t in_flight_len = 0;
static uint32_t submitted_us = 0;
static constexpr uint32_t transaction_timeout_us = 20000;
#endif
#endif

// Foreground only. Driver ISR never modifies these diagnostic counters.
#if HOST
static void record_completion(uint32_t elapsed, size_t written, uint8_t error)
{
    transport_stats.last_tx_us = elapsed;
    transport_stats.total_tx_us += elapsed;
    if (elapsed > transport_stats.max_tx_us) transport_stats.max_tx_us = elapsed;
    transport_stats.last_written = uint8_t(written);
    transport_stats.last_tx_error = error;
    if (!error) {
        ++transport_stats.tx_ok;
        transport_stats.consecutive_failures = 0;
    } else {
        ++transport_stats.tx_failed;
        ++transport_stats.consecutive_failures;
        if (transport_stats.consecutive_failures >= 3 || error == 0x80) {
            last_failure_ms = millis();
            recovery_pending = true;
        }
    }
}
#endif

void real_time_i2c::service()
{
    #if RT_ASYNC_HOST
    const uint32_t begin_us = micros();
    if (transport_stats.busy) {
        const uint32_t elapsed = uint32_t(begin_us - submitted_us);
        if (RT_MASTER.finished()) {
            const size_t written = RT_MASTER.get_bytes_transferred();
            uint8_t error = uint8_t(RT_MASTER.error());
            if (!error && written != in_flight_len) error = 0x81;
            transport_stats.busy = false;
            record_completion(elapsed, written, error);
        } else if (elapsed >= transaction_timeout_us) {
            const size_t written = RT_MASTER.get_bytes_transferred();
            RT_MASTER.end(); // Cancel before allowing reuse of the static buffer.
            transport_stats.busy = false;
            ++transport_stats.timeouts;
            record_completion(elapsed, written, 0x80);
        }
    }
    const uint32_t cost = uint32_t(micros() - begin_us);
    if (cost > transport_stats.service_max_us) transport_stats.service_max_us = cost;
    #endif
}

// Nano Wire calls onReceive from its Mbed I2CSlave thread. Protect both
// publication and consumption, including pending/length/counters.
static void lock_packet()
{
    #if defined(ARDUINO_ARDUINO_NANO33BLE)
    core_util_critical_section_enter();
    #endif
}
static void unlock_packet()
{
    #if defined(ARDUINO_ARDUINO_NANO33BLE)
    core_util_critical_section_exit();
    #endif
}

real_time_i2c::Stats real_time_i2c::stats()
{
    lock_packet();
    const Stats result = transport_stats;
    unlock_packet();
    return result;
}

void real_time_i2c::msg(float* data, int len)
{
    const uint32_t call_us = micros();
    real_time_i2c::service();
    if (len <= 0 || len > rt_data::len)
        return;
    uint8_t bytes[real_time_packet::max_bytes];
    const size_t packed_len = real_time_packet::pack(data, uint8_t(len), bytes);
    if (!packed_len)
    {
        ++transport_stats.pack_failed;
        static uint32_t last_report_ms = 0;
        if (!last_report_ms || uint32_t(millis() - last_report_ms) >= 5000) {
            last_report_ms = millis();
            for (int i = 0; i < len; ++i)
                if (!real_time_packet::fits_fixed_point(data[i]))
                    runtime_diagnostics::print("[TPACK] idx=%d value=%.8g\n", i, double(data[i]));
        }
        return;
    }
    #if HOST
        // Keep telemetry usable when this transport is called independently of
        // Exo. Do not depend on an unrelated IMU constructor enabling Wire.
        if (!host_initialized)
            real_time_i2c::init();
        #if RT_ASYNC_HOST
        if (transport_stats.busy) {
            // No queue: never overwrite an ISR-owned buffer or replay stale
            // GUI telemetry. Next scheduled upload will contain fresh data.
            ++transport_stats.busy_skipped;
            return;
        }
        #endif
        // After repeated failures, give the peer/bus time to recover. Never
        // busy-retry inside a control cycle or repeatedly replay an old packet.
        if (recovery_pending && uint32_t(millis() - last_failure_ms) < recovery_backoff_ms)
        {
            ++transport_stats.retry_skipped;
            return;
        }
        #if !RT_ASYNC_HOST
        const uint32_t begin_us = micros();
        #endif
        if (recovery_pending)
        {
            // Teensy Wire.begin() resets the peripheral/FIFOs and restores pins.
            // end() is a no-op on Teensy 4, so it would not recover this state.
            #if RT_ASYNC_HOST
            RT_MASTER.begin(100000);
            #else
            MY_WIRE.begin();
            MY_WIRE.setClock(100000);
            #endif
            ++transport_stats.recoveries;
            recovery_pending = false;
        }
        #if RT_ASYNC_HOST
        memcpy(in_flight, bytes, packed_len);
        in_flight_len = packed_len;
        submitted_us = micros();
        transport_stats.busy = true;
        RT_MASTER.write_async(RT_I2C_ADDR, in_flight, packed_len, true);
        #else
        MY_WIRE.beginTransmission(RT_I2C_ADDR);
        const size_t written = MY_WIRE.write(bytes, packed_len);
        const uint8_t error = MY_WIRE.endTransmission();
        record_completion(uint32_t(micros() - begin_us), written,
                          error ? error : (written == packed_len ? 0 : 0x81));
        #endif
    #endif
    const uint32_t cost = uint32_t(micros() - call_us);
    if (cost > transport_stats.submit_max_us) transport_stats.submit_max_us = cost;
}

#if defined(ARDUINO_ARDUINO_NANO33BLE)
static void on_receive(int byte_len)
{
    // Drain at most the bytes already buffered; no unbounded drain loop.
    if (byte_len < 4 || byte_len > int(real_time_packet::max_bytes) || (byte_len % 2))
    {
        const int pending = MY_WIRE.available();
        for (int i = 0; i < pending; ++i)
            MY_WIRE.read();
        lock_packet();
        ++transport_stats.invalid;
        unlock_packet();
        return;
    }
    uint8_t incoming[real_time_packet::max_bytes];
    for (int i = 0; i < byte_len; ++i)
    {
        if (!MY_WIRE.available())
        {
            lock_packet();
            ++transport_stats.invalid;
            unlock_packet();
            return;
        }
        incoming[i] = uint8_t(MY_WIRE.read());
    }
    const uint32_t arrival_ms = millis();
    lock_packet();
    if (new_bytes)
        ++transport_stats.overwritten;
    memcpy(byte_buffer, incoming, byte_len);
    received_bytes = uint8_t(byte_len);
    new_bytes = true;
    ++transport_stats.rx_packets;
    transport_stats.last_rx_ms = arrival_ms;
    unlock_packet();
}
#endif

void real_time_i2c::init()
{
    #if HOST
        #if RT_ASYNC_HOST
        // Init/re-init aborts any outstanding transaction before buffer reuse.
        RT_MASTER.begin(100000);
        transport_stats.async = true;
        transport_stats.busy = false;
        #else
        MY_WIRE.begin();
        MY_WIRE.setClock(100000);
        #endif
        host_initialized = true;
    #else
        MY_WIRE.begin(RT_I2C_ADDR);
        MY_WIRE.onReceive(on_receive);
    #endif
}

bool real_time_i2c::poll(float* pack_array, uint8_t* sample_count)
{
    uint8_t buff[real_time_packet::max_bytes];
    lock_packet();
    if (!new_bytes)
    {
        unlock_packet();
        return false;
    }
    const uint8_t length = received_bytes;
    memcpy(buff, byte_buffer, length);
    new_bytes = false;
    unlock_packet();

    uint8_t count = 0;
    if (!real_time_packet::unpack(buff, length, pack_array, count))
    {
        lock_packet();
        ++transport_stats.invalid;
        unlock_packet();
        return false;
    }
    if (sample_count)
        *sample_count = count;
    return true;
}
