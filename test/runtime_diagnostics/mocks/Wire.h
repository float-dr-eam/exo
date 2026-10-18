#pragma once
#include <vector>
#include <assert.h>
extern int critical_depth;
extern uint32_t fake_us;
struct FakeWire
{
    void (*callback)(int) = nullptr;
    std::vector<uint8_t> input, output;
    size_t cursor = 0;
    uint8_t error = 0;
    bool short_write = false;
    void begin() {}
    void begin(uint8_t) {}
    void onReceive(void (*cb)(int)) { callback = cb; }
    int available() { assert(critical_depth == 0); return int(input.size() - cursor); }
    int read() { assert(critical_depth == 0); return cursor < input.size() ? input[cursor++] : -1; }
    void deliver(const uint8_t* bytes, size_t count)
    {
        input.assign(bytes, bytes + count); cursor = 0;
        callback(int(count));
    }
    void beginTransmission(uint8_t) {}
    size_t write(const uint8_t* bytes, size_t count)
    {
        output.assign(bytes, bytes + count);
        return short_write ? count - 1 : count;
    }
    uint8_t endTransmission() { fake_us += 2500; return error; }
};
extern FakeWire Wire, Wire1;
