#pragma once
#define LOGGER_H
#include <string>
#include <stdint.h>
inline std::string String(uint32_t value) { return std::to_string(value); }
enum class LogLevel { Error };
namespace logger { template<class T> void println(const T&, LogLevel) {} }
