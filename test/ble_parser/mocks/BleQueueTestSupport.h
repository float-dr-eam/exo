#pragma once
#define LOGGER_H
#include <Arduino.h>
enum class LogLevel { Error, Warn };
namespace logger
{
    template <typename T> inline void print(const T&, LogLevel = LogLevel::Error) {}
    template <typename T> inline void println(const T&, LogLevel = LogLevel::Error) {}
}
