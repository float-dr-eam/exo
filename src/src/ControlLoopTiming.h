#ifndef CONTROL_LOOP_TIMING_H
#define CONTROL_LOOP_TIMING_H
#include <stdint.h>

// Foreground-only window statistics. State transitions discard mixed windows.
// dt = start-to-start period; work = body time including diagnostics/telemetry.
class ControlLoopTiming {
public:
    uint32_t n = 0, dt_max = 0, over_2ms = 0, over_25ms = 0;
    uint32_t work_n = 0, work_max = 0;
    uint64_t dt_sum = 0, work_sum = 0;
    void start(uint32_t now, uint16_t status) {
        if (!_have || status != _status) {
            clear_window();
            _have = true;
        } else {
            const uint32_t dt = now - _start;
            ++n; dt_sum += dt;
            if (dt > dt_max) dt_max = dt;
            if (dt > 2000) ++over_2ms;
            if (dt > 2500) ++over_25ms;
        }
        _start = now; _status = status;
    }
    void finish(uint32_t now) {
        const uint32_t work = now - _start;
        ++work_n; work_sum += work;
        if (work > work_max) work_max = work;
    }
    void clear_window() {
        n = dt_max = over_2ms = over_25ms = work_n = work_max = 0;
        dt_sum = work_sum = 0;
    }
    uint16_t status() const { return _status; }
private:
    uint32_t _start = 0;
    uint16_t _status = 0;
    bool _have = false;
};
#endif
