/**
 * @file CAN.h
 * @brief Foreground CAN routing API. The hardware driver lives only in CAN.cpp.
 */
#ifndef CAN_H
#define CAN_H

#include "Arduino.h"

#if defined(ARDUINO_TEENSY36) || defined(ARDUINO_TEENSY41)

struct CAN_message_t;

class CAN
{
public:
    using Receiver = void (*)(void*, const CAN_message_t&, uint32_t);

    struct Stats {
        uint32_t received = 0, dispatched = 0, invalid = 0, unmatched = 0;
        uint32_t overrun = 0, budget_hits = 0;
        uint32_t last_rx_id = 0, last_unmatched_id = 0;
        uint8_t last_rx_len = 0;
        bool last_rx_extended = false;
    };

    static CAN* getInstance();
    bool register_receiver(uint8_t id, bool extended, void* context, Receiver callback);
    void unregister_receiver(void* context);
    void poll();
    Stats stats() const;
    // FlexCAN: 1 = mailbox accepted, -1 = queued, 0 = not accepted.
    // None of these is an acknowledgement from the addressed motor.
    int send(CAN_message_t msg);
    CAN_message_t read();
    bool read(CAN_message_t& msg);

private:
    struct ReceiverSlot {
        uint8_t id = 0;
        bool extended = false;
        void* context = nullptr;
        Receiver callback = nullptr;
    };
    ReceiverSlot _receivers[12];
    Stats _stats;
    bool _polling = false;

    CAN();
};

#endif
#endif
