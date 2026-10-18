#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include <assert.h>
#include <stdio.h>

// Compile the actual transport implementation against small driver stubs.
#define Config_h
#define LOGGER_H
#define AK_Board_V0_3 3
#define BOARD_VERSION 4
#include "mocks/Wire.h"
uint32_t fake_us = 0;
int critical_depth = 0, critical_entries = 0;
FakeWire Wire, Wire1;

static void* checked_copy(void* target, const void* source, size_t count)
{
    #if defined(ARDUINO_ARDUINO_NANO33BLE)
    assert(critical_depth > 0); // Both shared-buffer write/read must be protected.
    #endif
    return memcpy(target, source, count);
}
#define memcpy checked_copy
#include "../../src/src/RealTimeI2C.cpp"
#undef memcpy
#include "../../src/src/HeartbeatClock.h"

int main()
{
    real_time_i2c::init();
    float values[13] = {1,2,3,4,5,6,7,8,9,10,11,2,2};
    uint8_t bytes[real_time_packet::max_bytes];
    #if defined(ARDUINO_ARDUINO_NANO33BLE)
    assert(Wire.callback != nullptr);
    float result[13] = {0}; uint8_t count = 0;
    assert(!real_time_i2c::poll(result, &count));
    const size_t full = real_time_packet::pack(values, 13, bytes);
    Wire.deliver(bytes, full);
    assert(real_time_i2c::poll(result, &count));
    assert(count == 13 && result[0] == 1 && result[12] == 2);
    assert(!real_time_i2c::poll(result, &count));
    Wire.deliver(bytes, full);
    const size_t legacy = real_time_packet::pack(values, 11, bytes);
    Wire.deliver(bytes, legacy);
    assert(real_time_i2c::poll(result, &count));
    assert(count == 11 && result[11] == 0 && result[12] == 0);
    assert(real_time_i2c::stats().overwritten == 1);
    Wire.deliver(bytes, 3);
    assert(Wire.available() == 0 && real_time_i2c::stats().invalid == 1);
    bytes[1] = 13; // Wrong sample count for the actual 24-byte packet.
    Wire.deliver(bytes, legacy);
    assert(!real_time_i2c::poll(result, &count));
    assert(real_time_i2c::stats().invalid == 2);
    assert(critical_depth == 0 && critical_entries > 0);
    #else
    real_time_i2c::msg(values, 13);
    assert(Wire.output.size() == 28 && real_time_i2c::stats().tx_ok == 1);
    Wire.error = 2;
    real_time_i2c::msg(values, 13);
    assert(real_time_i2c::stats().tx_failed == 1 && real_time_i2c::stats().last_tx_error == 2);
    Wire.error = 0; Wire.short_write = true;
    real_time_i2c::msg(values, 13);
    assert(real_time_i2c::stats().tx_failed == 2);
    values[0] = 400;
    real_time_i2c::msg(values, 13);
    assert(real_time_i2c::stats().pack_failed == 1);
    assert(real_time_i2c::stats().max_tx_us == 2500);
    #endif
    HeartbeatClock heartbeat;
    assert(!heartbeat.update(0)); assert(!heartbeat.update(499));
    assert(heartbeat.update(500)); assert(heartbeat.update(999));
    assert(!heartbeat.update(1000));
    assert(heartbeat.update(0xffffff00u));
    assert(!heartbeat.update(300)); // Wraparound and foreground-only progress.
    puts("PASS: actual I2C transport with driver stubs, bounded drain, protected snapshots, counters and heartbeat wraparound");
}
