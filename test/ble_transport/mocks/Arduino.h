#pragma once
#include <stdint.h>
#include <string.h>
using byte = uint8_t;
constexpr int HEX = 16;
inline unsigned long millis() { static unsigned long t = 0; return t++; }
struct Stream {
    void print(...) {}
    void println(...) {}
    void flush() {}
};
