#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#define Config_h
#define LOGGER_H
#define AK_Board_V0_3 3
#ifndef BOARD_VERSION
#define BOARD_VERSION 4
#endif
#define REAL_TIME_I2C_ASYNC 1
#include "mocks/Wire.h"
#include "mocks/imx_rt1060/imx_rt1060_i2c_driver.h"
uint32_t fake_us = 0;
int critical_depth = 0;
FakeWire Wire, Wire1;
FakeMaster Master, Master1;
#include "../../src/src/RealTimeI2C.cpp"
#include "../../src/src/ControlLoopTiming.h"

int main() {
    float values[13] = {1};
    real_time_i2c::msg(values, 13);
    assert(fake_us == 0); // Submit must not wait for the simulated slave.
    assert(RT_MASTER.starts == 1 && real_time_i2c::stats().busy);
    assert(Wire.tx_calls == 0 && Wire1.tx_calls == 0);
    uint8_t snapshot[28]; memcpy(snapshot, RT_MASTER.buffer, 28);
    values[0] = 2;
    real_time_i2c::msg(values, 13);
    assert(RT_MASTER.starts == 1 && real_time_i2c::stats().busy_skipped == 1);
    assert(memcmp(snapshot, RT_MASTER.buffer, 28) == 0);
    // Six 2 ms control iterations proceed during a 12.5 ms transfer.
    for (unsigned i = 1; i <= 6; ++i) {
        fake_us = i * 2000; real_time_i2c::service();
        assert(fake_us == i * 2000 && real_time_i2c::stats().busy);
    }
    fake_us = 12540; RT_MASTER.complete(); real_time_i2c::service();
    assert(real_time_i2c::stats().tx_ok == 1 && !real_time_i2c::stats().busy);
    assert(real_time_i2c::stats().max_tx_us == 12540);
    real_time_i2c::service(); assert(real_time_i2c::stats().tx_ok == 1);
    // Timeout cancels ISR ownership; cooldown never queues/replays the packet.
    real_time_i2c::msg(values, 13);
    fake_us += 20000; real_time_i2c::service();
    assert(RT_MASTER.buffer == nullptr && real_time_i2c::stats().timeouts == 1);
    assert(real_time_i2c::stats().last_tx_error == 0x80);
    const unsigned starts = RT_MASTER.starts;
    for (int i = 0; i < 100; ++i) real_time_i2c::msg(values, 13);
    assert(RT_MASTER.starts == starts && real_time_i2c::stats().retry_skipped == 100);
    fake_us += 250000; values[0] = 3; real_time_i2c::msg(values, 13);
    assert(real_time_i2c::stats().recoveries == 1 && RT_MASTER.buffer[2] == 44 && RT_MASTER.buffer[3] == 1);
    RT_MASTER.complete(9, 0); real_time_i2c::service();
    assert(real_time_i2c::stats().tx_failed == 2);
    real_time_i2c::msg(values, 13); RT_MASTER.complete(0, 27); real_time_i2c::service();
    assert(real_time_i2c::stats().last_tx_error == 0x81);
    fake_us += 250000;
    fake_us = 0xfffffff0u; real_time_i2c::msg(values, 13);
    fake_us += 1000; RT_MASTER.complete(); real_time_i2c::service();
    assert(real_time_i2c::stats().last_tx_us == 1000);
    assert(real_time_i2c::stats().consecutive_failures == 0);
    const unsigned before_invalid = RT_MASTER.starts;
    values[0] = 400; real_time_i2c::msg(values, 13);
    assert(RT_MASTER.starts == before_invalid && real_time_i2c::stats().pack_failed == 1);

    ControlLoopTiming timing;
    timing.start(0xfffffff0u, 7); timing.finish(0x10);
    timing.start(1984, 7); timing.finish(2084);
    assert(timing.n == 1 && timing.dt_sum == 2000 && timing.work_max == 100);
    timing.start(14484, 7); timing.finish(14584);
    assert(timing.dt_max == 12500 && timing.over_2ms == 1 && timing.over_25ms == 1);
    timing.start(16484, 2); // Start transition must not mix inactive/active stats.
    assert(timing.n == 0 && timing.work_n == 0 && timing.status() == 2);
    timing.finish(16584); timing.start(18484, 2);
    assert(timing.n == 1 && timing.dt_sum == 2000);
    timing.clear_window(); timing.finish(18584); timing.start(20484, 2);
    assert(timing.n == 1 && timing.dt_sum == 2000 && timing.work_n == 1);
    puts("async I2C ownership/latency/drop/timeout/recovery/rollover and loop timing PASS");
}
