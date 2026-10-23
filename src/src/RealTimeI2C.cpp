#include "RealTimeI2C.h"
#include "Config.h"
#include "Logger.h"
#include <Wire.h>
#include <string.h>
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
#endif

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
    if (len <= 0 || len > rt_data::len)
        return;
    uint8_t bytes[real_time_packet::max_bytes];
    const size_t packed_len = real_time_packet::pack(data, uint8_t(len), bytes);
    if (!packed_len)
    {
        ++transport_stats.pack_failed;
        return;
    }
    #if HOST
        // Keep telemetry usable when this transport is called independently of
        // Exo. Do not depend on an unrelated IMU constructor enabling Wire.
        if (!host_initialized)
            real_time_i2c::init();
        // After repeated failures, give the peer/bus time to recover. Never
        // busy-retry inside a control cycle or repeatedly replay an old packet.
        if (recovery_pending && uint32_t(millis() - last_failure_ms) < recovery_backoff_ms)
        {
            ++transport_stats.retry_skipped;
            return;
        }
        const uint32_t begin_us = micros();
        if (recovery_pending)
        {
            // Teensy Wire.begin() resets the peripheral/FIFOs and restores pins.
            // end() is a no-op on Teensy 4, so it would not recover this state.
            MY_WIRE.begin();
            MY_WIRE.setClock(100000);
            ++transport_stats.recoveries;
            recovery_pending = false;
        }
        MY_WIRE.beginTransmission(RT_I2C_ADDR);
        const size_t written = MY_WIRE.write(bytes, packed_len);
        transport_stats.last_written = uint8_t(written);
        const uint8_t error = MY_WIRE.endTransmission();
        transport_stats.last_tx_us = uint32_t(micros() - begin_us);
        if (transport_stats.last_tx_us > transport_stats.max_tx_us)
            transport_stats.max_tx_us = transport_stats.last_tx_us;
        transport_stats.last_tx_error = error;
        if (written == packed_len && error == 0)
        {
            ++transport_stats.tx_ok;
            transport_stats.consecutive_failures = 0;
        }
        else
        {
            ++transport_stats.tx_failed;
            ++transport_stats.consecutive_failures;
            if (transport_stats.consecutive_failures >= 3)
            {
                last_failure_ms = millis();
                recovery_pending = true;
            }
        }
    #endif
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
        MY_WIRE.begin();
        MY_WIRE.setClock(100000);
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
