#pragma once
#include <deque>
#include <stdint.h>
enum { CAN0, CAN1, RX_SIZE_256, TX_SIZE_16 };
struct CAN_message_t {
    uint32_t id = 0;
    struct { bool extended = false, remote = false, overrun = false; } flags;
    uint8_t len = 8, buf[8] = {};
};
extern std::deque<CAN_message_t> fake_can_frames;
extern unsigned fake_can_constructors;
extern unsigned fake_can_generic_reads;
inline int& fake_can_write_result() { static int value = 1; return value; }
template<int Port, int Rx, int Tx> struct FlexCAN_T4 {
    FlexCAN_T4() { ++fake_can_constructors; }
    void begin() {}
    void setBaudRate(uint32_t) {}
    int write(const CAN_message_t&) { return fake_can_write_result(); }
    bool read(CAN_message_t& message) {
        ++fake_can_generic_reads;
        return readMB(message);
    }
    bool readMB(CAN_message_t& message) {
        if (fake_can_frames.empty()) return false;
        const bool previous_overrun = message.flags.overrun;
        message = fake_can_frames.front();
        // Match the real readMB: a healthy frame does not clear this flag.
        message.flags.overrun = previous_overrun || message.flags.overrun;
        fake_can_frames.pop_front();
        return true;
    }
};
