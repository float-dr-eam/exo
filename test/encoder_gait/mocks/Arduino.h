#pragma once
#include <stdint.h>
#include <stddef.h>
#include <string>
using String = std::string;
constexpr uint8_t HIGH = 1, LOW = 0;
struct DataTestSerial {
    template <typename T> void print(const T&) {}
    void flush() {}
};
extern DataTestSerial Serial;
