#include "../../src/src/BleTransport.h"
#include <assert.h>
#include <stdio.h>
#include <string>
#include <vector>

using namespace ble_transport;

static std::string transmit(Handshake& handshake, uint32_t& now)
{
    std::string wire;
    while (handshake.phase() != Handshake::Phase::awaiting_ack) {
        const uint8_t* bytes = nullptr;
        const size_t length = handshake.peek(now, bytes);
        assert(length > 0 && length <= chunk_bytes);
        wire.append(reinterpret_cast<const char*>(bytes), length);
        handshake.sent(now);
        now += Handshake::interval_ms;
    }
    return wire;
}

int main()
{
    TxProgress progress;
    assert(!progress.check(12000));
    progress.blocked(12010);
    progress.blocked(12100);
    assert(!progress.check(12359));
    progress.sent();
    assert(!progress.check(16000));
    progress.blocked(0xfffffff0u);
    assert(!progress.check(333));
    assert(progress.check(334));
    progress.sent();
    assert(progress.tripped());
    progress.reset();
    assert(!progress.check(50000));
    const char standard[] = "123456789";
    assert(crc32(reinterpret_cast<const uint8_t*>(standard), 9) == 0xcbf43926u);
    const std::string body = "f,|t,Torque Feedback (R),Desired Torque (R),Torque Feedback (L),Desired Torque (L)|Hip(L),65,step,6,Amplitude|v,65,6,1,2000,5,2000,0,0,0,0,100|,??";
    Handshake handshake;
    uint32_t now = 0xfffffff0u; // Exercise the millis rollover during a transfer.
    assert(handshake.start(body.c_str(), body.size(), now));
    const uint32_t checksum = handshake.checksum();
    const uint8_t* bytes = nullptr;
    size_t length = handshake.peek(now, bytes);
    assert(std::string(reinterpret_cast<const char*>(bytes), length) == "READY");
    // A failed BLE submission must offer the identical block again.
    length = handshake.peek(now + 1, bytes);
    assert(std::string(reinterpret_cast<const char*>(bytes), length) == "READY");
    const auto wire = transmit(handshake, now);
    char header[40];
    snprintf(header, sizeof(header), "READYHS2,%lu,%08lX|", (unsigned long)body.size(), (unsigned long)checksum);
    assert(wire == std::string(header) + body + "\n");
    assert(!handshake.acknowledge(checksum ^ 1u));
    assert(!handshake.complete());
    assert(handshake.acknowledge(checksum));
    assert(handshake.complete());
    assert(!handshake.acknowledge(checksum)); // Duplicate ACK is harmless.

    // A missing/corrupt chunk cannot be accepted by the receiver's CRC check;
    // retry starts from READY, never from the damaged tail of the previous row.
    assert(handshake.retry(now));
    auto retried = transmit(handshake, now);
    assert(retried == wire);
    std::string damaged = body;
    damaged.erase(19, 19);
    assert(crc32(reinterpret_cast<const uint8_t*>(damaged.data()), damaged.size()) != checksum);
    handshake.poll(now + Handshake::ack_timeout_ms);
    assert(handshake.attempts() == 3);
    now += Handshake::ack_timeout_ms;
    assert(transmit(handshake, now) == wire);
    handshake.poll(now + Handshake::ack_timeout_ms);
    assert(handshake.phase() == Handshake::Phase::failed);
    assert(!handshake.retry(now));
    handshake.reset();
    assert(!handshake.acknowledge(checksum));
    assert(!handshake.start(nullptr, 100, 0));
    assert(!handshake.start(body.c_str(), 25000, 0));
    assert(handshake.start(body.c_str(), body.size(), 0));
    handshake.poll(Handshake::attempt_timeout_ms);
    assert(handshake.attempts() == 2); // No HCI credits: bounded recovery, no spin.

    const std::string largest(24999, 'x');
    assert(handshake.start(largest.c_str(), largest.size(), 0));
    now = 0;
    const std::string large_wire = transmit(handshake, now);
    assert(handshake.attempts() == 1 && now > 26000 && now < Handshake::attempt_timeout_ms);
    assert(large_wire.size() > largest.size());
    assert(handshake.acknowledge(handshake.checksum()));

    Notifications notifications;
    const std::string rt = "S?13c0n100n125n100n50n30n50n30n10n10n0n300n200n";
    const std::string ack = "Sa5c65n600n0n100n0n";
    assert(notifications.enqueue(reinterpret_cast<const uint8_t*>(rt.data()), rt.size(), true));
    assert(!notifications.enqueue(reinterpret_cast<const uint8_t*>(rt.data()), rt.size(), true));
    assert(notifications.enqueue(reinterpret_cast<const uint8_t*>(ack.data()), ack.size(), false));
    std::string delivered;
    unsigned frames = 0;
    while (notifications.size()) {
        const size_t first = notifications.peek(bytes);
        const std::string offered(reinterpret_cast<const char*>(bytes), first);
        const size_t second = notifications.peek(bytes);
        assert(first == second && offered == std::string(reinterpret_cast<const char*>(bytes), second));
        assert(first > 0 && first <= 19);
        delivered += offered;
        if (notifications.sent(first)) ++frames;
    }
    assert(frames == 2 && delivered == rt + ack); // Control ACK never splits an RT frame.
    assert(notifications.enqueue(reinterpret_cast<const uint8_t*>(rt.data()), rt.size(), true));
    assert(notifications.enqueue(reinterpret_cast<const uint8_t*>(ack.data()), ack.size(), false, true));
    assert(notifications.peek(bytes) == ack.size() && *bytes == 'S' && bytes[1] == 'a');
    assert(notifications.sent(ack.size()));
    assert(notifications.peek(bytes) == 19 && bytes[1] == '?');
    assert(!notifications.sent(19));
    assert(notifications.enqueue(reinterpret_cast<const uint8_t*>(ack.data()), ack.size(), false, true));
    assert(notifications.peek(bytes) > 0 && *bytes == uint8_t(rt[19]));
    notifications.reset();
    for (unsigned i = 0; i < Notifications::capacity - 2; ++i)
        assert(notifications.enqueue(reinterpret_cast<const uint8_t*>(ack.data()), ack.size(), false));
    assert(!notifications.enqueue(reinterpret_cast<const uint8_t*>(ack.data()), ack.size(), false));
    for (unsigned i = 0; i < 2; ++i)
        assert(notifications.enqueue(reinterpret_cast<const uint8_t*>(ack.data()), ack.size(), false, true));
    assert(!notifications.enqueue(reinterpret_cast<const uint8_t*>(ack.data()), ack.size(), false, true));
    assert(!notifications.sending_reply());
    assert(notifications.sent(ack.size()) && notifications.sent(ack.size()));
    assert(notifications.sending_reply());
    assert(notifications.enqueue(reinterpret_cast<const uint8_t*>(rt.data()), rt.size(), true));
    notifications.reset();
    assert(notifications.peek(bytes) == 0);
    assert(!notifications.enqueue(reinterpret_cast<const uint8_t*>(rt.data()), 225, false));
    puts("PASS: HS2 CRC32, MTU19 chunks, failed-write retry, ACK gating, lost blocks, bounded retries, rollover and atomic notification frames");
}
