#ifndef HEARTBEAT_CLOCK_H
#define HEARTBEAT_CLOCK_H
#include <stdint.h>

// Advance only after foreground work completes, never from a timer ISR.
class HeartbeatClock
{
public:
    bool update(uint32_t now_ms)
    {
        if (uint32_t(now_ms - last_ms) >= 500)
        {
            last_ms = now_ms;
            state = !state;
        }
        return state;
    }
private:
    uint32_t last_ms = 0;
    bool state = false;
};
#endif
