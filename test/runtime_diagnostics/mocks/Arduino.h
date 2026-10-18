#pragma once
#include <stdint.h>
#include <stddef.h>
extern uint32_t fake_us;
inline uint32_t micros() { return fake_us; }
inline uint32_t millis() { return fake_us / 1000; }
