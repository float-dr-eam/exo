#include "CAN.h"

#if defined(ARDUINO_TEENSY36) || defined(ARDUINO_TEENSY41)

#include "FlexCAN_T4.h"
#include "Logger.h"

namespace
{
#if defined(ARDUINO_TEENSY36)
    using MotorCANBus = FlexCAN_T4<CAN0, RX_SIZE_256, TX_SIZE_16>;
#else
    using MotorCANBus = FlexCAN_T4<CAN1, RX_SIZE_256, TX_SIZE_16>;
#endif

    MotorCANBus& motor_bus()
    {
        // FlexCAN_T4 keeps its ISR instance pointers in translation-unit-local
        // statics. Constructing the driver and calling begin() from different
        // units can install an ISR that reads a different, null instance pointer.
        // Keep every driver operation and template instantiation in this file.
        static MotorCANBus bus;
        return bus;
    }
}

CAN::CAN()
{
    motor_bus().begin();
    motor_bus().setBaudRate(1000000);
}

CAN* CAN::getInstance()
{
    static CAN instance;
    return &instance;
}

bool CAN::register_receiver(uint8_t id, bool extended, void* context, Receiver callback)
{
    for (auto& receiver : _receivers) {
        if (!receiver.callback || receiver.context == context) {
            receiver.id = id;
            receiver.extended = extended;
            receiver.context = context;
            receiver.callback = callback;
            return true;
        }
    }
    return false;
}

void CAN::unregister_receiver(void* context)
{
    for (auto& receiver : _receivers)
        if (receiver.context == context) receiver.callback = nullptr;
}

void CAN::poll()
{
    if (_polling) return;
    _polling = true;
    CAN_message_t msg = {};
    unsigned count = 0;
    while (count < 32 && read(msg)) {
        ++count;
        ++_stats.received;
        _stats.last_rx_id = msg.id;
        _stats.last_rx_len = msg.len;
        _stats.last_rx_extended = msg.flags.extended;
        if (msg.flags.overrun) ++_stats.overrun;
        if (msg.flags.remote || msg.len > 8 ||
            (msg.flags.extended ? msg.len != 8 : msg.len < 6)) {
            ++_stats.invalid;
            continue;
        }
        const uint8_t id = msg.flags.extended ? uint8_t(msg.id) : msg.buf[0];
        bool matched = false;
        for (const auto& receiver : _receivers) {
            if (receiver.callback && receiver.id == id && receiver.extended == msg.flags.extended) {
                receiver.callback(receiver.context, msg, micros());//使用回调函数处理
                ++_stats.dispatched;
                matched = true;
                break;
            }
        }
        if (!matched) {
            ++_stats.unmatched;
            _stats.last_unmatched_id = msg.id;
        }
    }
    if (count == 32) ++_stats.budget_hits;
    _polling = false;
}

CAN::Stats CAN::stats() const
{
    return _stats;
}

int CAN::send(CAN_message_t msg)
{
    const int result = motor_bus().write(msg);
    if (result == 0)
        logger::println("Error Sending" + String(msg.id), LogLevel::Error);
    return result;
}

CAN_message_t CAN::read()
{
    CAN_message_t msg = {};
    read(msg);
    return msg;
}

bool CAN::read(CAN_message_t& msg)
{
    // readMB sets overrun only when true, so clear fields before every read.
    msg = {};
    // begin() leaves FIFO disabled. Read the configured mailboxes directly.
    return motor_bus().readMB(msg) != 0;
}

#endif
