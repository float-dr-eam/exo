#pragma once
#include <stdint.h>
#include <stddef.h>
#include <cstring>
#include <deque>
#include <vector>
extern uint32_t fake_us;
inline uint32_t micros() { const uint32_t now = fake_us; fake_us += 101; return now; }
struct FakeUARTSerial
{
    std::deque<uint8_t> rx;
    std::vector<uint8_t> tx;
    unsigned invalid_reads = 0;
    void begin(unsigned long) {}
    void setTimeout(unsigned long) {}
    int available() { return int(rx.size()); }
    int read()
    {
        if (rx.empty()) { ++invalid_reads; return -1; }
        const int c = rx.front(); rx.pop_front(); return c;
    }
    size_t write(uint8_t c) { tx.push_back(c); return 1; }
    void flush() {}
};
extern FakeUARTSerial Serial8;
extern FakeUARTSerial Serial1;
