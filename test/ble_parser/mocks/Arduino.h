#pragma once
#include <stdint.h>
#include <stddef.h>
#include <cstring>
#include <cmath>
#include <cstdio>
using byte = uint8_t;
inline char* itoa(int value, char* buffer, int)
{
    std::sprintf(buffer, "%d", value);
    return buffer;
}
