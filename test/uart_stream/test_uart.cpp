#include <assert.h>
#include <cmath>
#include <stdio.h>
#include <vector>
#include <algorithm>
#include "../../src/src/UARTHandler.h"

uint32_t fake_us = 0;
FakeUARTSerial Serial8, Serial1;
#if defined(ARDUINO_ARDUINO_NANO33BLE)
static const size_t incoming_width = 2;
static const size_t outgoing_width = 4;
#else
static const size_t incoming_width = 4;
static const size_t outgoing_width = 2;
#endif

static std::vector<uint8_t> encode(const std::vector<uint8_t>& raw)
{
    std::vector<uint8_t> wire(1, END);
    for (uint8_t c : raw)
    {
        if (c == END) { wire.push_back(ESC); wire.push_back(ESC_END); }
        else if (c == ESC) { wire.push_back(ESC); wire.push_back(ESC_ESC); }
        else wire.push_back(c);
    }
    wire.push_back(END);
    return wire;
}
static std::vector<uint8_t> frame(uint8_t command, uint8_t joint, unsigned values)
{
    std::vector<uint8_t> raw{command, joint};
    for (unsigned i = 0; i < values; ++i)
    {
        const float value = float(int(i) - 20) / 4;
        const int16_t fixed = int16_t(value * 100);
        const uint8_t* bytes = incoming_width == 4
            ? reinterpret_cast<const uint8_t*>(&value)
            : reinterpret_cast<const uint8_t*>(&fixed);
        raw.insert(raw.end(), bytes, bytes + incoming_width);
    }
    return encode(raw);
}
static void feed(const std::vector<uint8_t>& bytes, size_t first, size_t last)
{
    MY_SERIAL.rx.insert(MY_SERIAL.rx.end(), bytes.begin() + first, bytes.begin() + last);
}
static void drain(UARTHandler* uart, std::vector<UART_msg_t>& messages, float timeout = RX_TIMEOUT_US)
{
    unsigned calls = 0;
    while (MY_SERIAL.available())
    {
        assert(++calls < 10000);
        const auto msg = uart->poll(timeout);
        if (msg.command) messages.push_back(msg);
    }
}
static void expect(const std::vector<UART_msg_t>& messages, unsigned values, uint8_t command = 17, uint8_t joint = 65)
{
    assert(messages.size() == 1);
    const auto& msg = messages.front();
    assert(msg.command == command && msg.joint_id == joint && msg.len == values);
    for (unsigned i = 0; i < values; ++i)
        assert(std::fabs(msg.data[i] - float(int(i) - 20) / 4) < .00001f);
}
int main()
{
    UARTHandler* uart = UARTHandler::get_instance();
    // Match the one-value commands sent around Start Trial: calibration,
    // refinement, status and motor enable. Every boundary must retain data[0].
    for (uint8_t command : {10, 12, 4, 14})
    {
        std::vector<uint8_t> raw{command, 0};
        const float enabled = 1;
        const int16_t fixed = 100;
        const uint8_t* bytes = incoming_width == 4
            ? reinterpret_cast<const uint8_t*>(&enabled)
            : reinterpret_cast<const uint8_t*>(&fixed);
        raw.insert(raw.end(), bytes, bytes + incoming_width);
        const auto small = encode(raw);
        for (size_t split = 0; split <= small.size(); ++split)
        {
            std::vector<UART_msg_t> messages;
            feed(small, 0, split); drain(uart, messages);
            feed(small, split, small.size()); drain(uart, messages);
            assert(messages.size() == 1 && messages[0].command == command);
            assert(messages[0].joint_id == 0 && messages[0].len == 1);
            assert(messages[0].data[0] == 1 && messages[0].data[1] == 0);
        }
    }
    // Header-only requests are valid; header-only updates are left to command
    // validation. Transport decoding must initialize every unused data slot.
    const auto request = frame(3, 65, 0);
    std::vector<UART_msg_t> no_payload;
    feed(request, 0, request.size()); drain(uart, no_payload);
    assert(no_payload.size() == 1 && no_payload[0].len == 0);
    assert(no_payload[0].command == 3 && no_payload[0].data[0] == 0);

    const auto valid = frame(17, 65, 31);
    // Every split, plus an empty poll between chunks. Includes 0xC0/0xDB in
    // values where present; explicit escaped-header tests below cover both.
    for (size_t split = 0; split <= valid.size(); ++split)
    {
        std::vector<UART_msg_t> messages;
        feed(valid, 0, split); drain(uart, messages);
        assert(uart->poll().command == 0);
        feed(valid, split, valid.size()); drain(uart, messages);
        expect(messages, 31);
    }
    // Repeated timeouts used to recopy old+new bytes past the 192-byte array.
    for (unsigned repeat = 0; repeat < 20; ++repeat)
    {
        std::vector<UART_msg_t> messages;
        for (size_t i = 0; i < valid.size(); ++i)
        {
            feed(valid, i, i + 1); drain(uart, messages);
        }
        expect(messages, 31);
    }
    const auto escaped = frame(END, ESC, 4);
    for (size_t split = 0; split <= escaped.size(); ++split)
    {
        std::vector<UART_msg_t> messages;
        feed(escaped, 0, split); drain(uart, messages);
        feed(escaped, split, escaped.size()); drain(uart, messages);
        expect(messages, 4, END, ESC);
    }
    // Exact-capacity decoded frame accepted whenever payload alignment allows;
    // larger frames must be discarded in full, then the next frame accepted.
    const unsigned max_values = (MAX_RX_LEN - 2) / incoming_width;
    std::vector<UART_msg_t> messages;
    const auto boundary = frame(17, 65, max_values);
    feed(boundary, 0, boundary.size()); drain(uart, messages);
    expect(messages, max_values);

    for (unsigned count : {unsigned(MAX_RX_LEN + 1), 512u, 4096u})
    {
        messages.clear();
        auto oversized = encode(std::vector<uint8_t>(count, 0x44));
        // Leave the oversized frame open across multiple polls.
        feed(oversized, 0, oversized.size() - 1); drain(uart, messages);
        assert(messages.empty());
        feed(oversized, oversized.size() - 1, oversized.size());
        feed(valid, 0, valid.size()); drain(uart, messages);
        expect(messages, 31);
    }
    // Reject short headers, fractional payloads, invalid and dangling escapes.
    const std::vector<std::vector<uint8_t>> malformed{
        encode({17}), encode({17, 65, 9}),
        {END, 17, 65, ESC, 1, 2, 3, 4, END},
        {END, 17, 65, ESC, END}
    };
    for (const auto& bytes : malformed)
    {
        messages.clear();
        feed(bytes, 0, bytes.size()); feed(valid, 0, valid.size());
        drain(uart, messages); expect(messages, 31);
    }
    // Four frames can be queued together; each is emitted exactly once.
    messages.clear();
    for (unsigned i = 0; i < 4; ++i) feed(valid, 0, valid.size());
    drain(uart, messages); assert(messages.size() == 4);
    // 256 available bytes formerly narrowed to zero. Zero timeout is bounded
    // and still progresses through garbage until a subsequent END.
    MY_SERIAL.rx.insert(MY_SERIAL.rx.end(), 256, 0x11);
    assert(uart->check_for_data() == 255);
    const size_t before = MY_SERIAL.rx.size();
    assert(uart->poll(0).command == 0);
    assert(MY_SERIAL.rx.size() < before);
    MY_SERIAL.rx.push_back(END);
    messages.clear(); feed(valid, 0, valid.size()); drain(uart, messages);
    expect(messages, 31);
    // Integer elapsed time works at large uptime and across micros rollover.
    for (uint32_t start : {0x20000000u, 0xFFFFFF00u})
    {
        fake_us = start; messages.clear();
        feed(valid, 0, valid.size()); drain(uart, messages);
        expect(messages, 31);
    }
    // Verify sender wire representation without assuming receiver encoding.
    MY_SERIAL.tx.clear();
    float out[] = {1.25f, -2.5f};
    uart->UART_msg(21, 33, 65, nullptr); // Null payload must be rejected.
    assert(MY_SERIAL.tx.empty());
    uart->UART_msg(21, 2, 65, out);
    std::vector<uint8_t> raw{21, 65};
    for (float value : out)
    {
        const int16_t fixed = int16_t(value * 100);
        const uint8_t* bytes = outgoing_width == 4
            ? reinterpret_cast<const uint8_t*>(&value)
            : reinterpret_cast<const uint8_t*>(&fixed);
        raw.insert(raw.end(), bytes, bytes + outgoing_width);
    }
    assert(MY_SERIAL.tx == encode(raw));
    MY_SERIAL.tx.clear();
    float many[UART_MSG_T_MAX_DATA_LEN] = {};
    uart->UART_msg(21, UART_MSG_T_MAX_DATA_LEN, 65, many);
    assert(MY_SERIAL.tx.empty());
    assert(MY_SERIAL.invalid_reads == 0);
    puts("PASS: production UART SLIP, both encodings, every split, repeated timeout, escape split, bounds, malformed frames, rollover and sender limits");
}
