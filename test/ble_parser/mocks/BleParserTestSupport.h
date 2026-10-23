#pragma once
// Only board-dependent dependencies are replaced. Compile the production
// BleParser.cpp/.h and BleMessage.cpp/.h, including the receive/copy logic.
#define BLE_COMMANDS_H
#define GATT_DB_H
#define Utilities_h
#define LOGGER_H
#define BLEMESSAGEQUEUE_H
#include <Arduino.h>
enum class LogLevel { Error };
namespace logger
{
    template <typename T> inline void print(const T&, LogLevel = LogLevel::Error) {}
    template <typename T> inline void println(const T&, LogLevel = LogLevel::Error) {}
}
namespace utils
{
    inline int get_char_length(int value)
    {
        char buffer[32];
        return std::snprintf(buffer, sizeof(buffer), "%d", value);
    }
}
namespace ble
{
    struct Command { char command; int length; };
    // The same relevant command lengths as ble_commands.h, including an
    // outbound-only 11-value command that cannot fit the inbound buffer.
    static const Command commands[] = {
        {'E', 0}, {'w', 0}, {'x', 0}, {'N', 0},
        {'f', 4}, {'R', 2}, {'A', 1}, {'?', 11}
    };
}
