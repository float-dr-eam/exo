#include <assert.h>
#include <deque>
#include <stdio.h>
#include <vector>
#include "mocks/CanTestLogger.h"
#include "mocks/FlexCAN_T4.h"
#include "../../src/src/CAN.h"
uint32_t fake_us = 1234;
unsigned fake_can_constructors = 0;
unsigned fake_can_generic_reads = 0;
std::deque<CAN_message_t> fake_can_frames;
CAN* can_from_other_translation_unit();
struct Sink { std::vector<int> currents, errors; };
static void receive(void* context, const CAN_message_t& frame, uint32_t time)
{
    assert(time == fake_us);
    Sink& sink = *static_cast<Sink*>(context);
    sink.currents.push_back(frame.buf[5]);
    sink.errors.push_back(frame.buf[7]);
    CAN::getInstance()->poll(); // Reentrant calls must not recursively drain.
}
static CAN_message_t reply(uint8_t id, int value, int error = 0)
{
    CAN_message_t frame; frame.id = id; frame.flags.extended = true;
    frame.buf[5] = value; frame.buf[7] = error; return frame;
}
int main()
{
    CAN* bus = CAN::getInstance();
    assert(can_from_other_translation_unit() == bus && fake_can_constructors == 1);
    for (int result : {1, -1, 0}) {
        fake_can_write_result() = result;
        assert(bus->send(reply(33, 0)) == result);
    }
    fake_can_write_result() = 1;
    Sink left, right, legacy;
    assert(bus->register_receiver(65, true, &left, receive));
    assert(bus->register_receiver(33, true, &right, receive));
    assert(bus->register_receiver(36, false, &legacy, receive));
    // Arrival order differs from left-then-right control order; no frame is lost.
    fake_can_frames = {reply(33, 10), reply(33, 11, 2), reply(65, 20), reply(33, 12)};
    bus->poll();
    assert((right.currents == std::vector<int>{10, 11, 12}));
    assert((right.errors == std::vector<int>{0, 2, 0}));
    assert((left.currents == std::vector<int>{20}));
    bus->poll(); assert(right.currents.size() == 3); // No replay of stale feedback.
    auto short_frame = reply(33, 1); short_frame.len = 4;
    auto remote = reply(33, 1); remote.flags.remote = true;
    auto old = reply(0, 9); old.flags.extended = false; old.len = 6; old.buf[0] = 36;
    fake_can_frames = {short_frame, remote, reply(99, 1), old};
    bus->poll();
    assert(bus->stats().invalid == 2 && bus->stats().unmatched == 1 && legacy.currents.size() == 1);
    assert(bus->stats().last_unmatched_id == 99);
    assert(!bus->stats().last_rx_extended && bus->stats().last_rx_len == 6);
    for (int i = 0; i < 40; ++i) fake_can_frames.push_back(reply(65, i));
    bus->poll(); assert(fake_can_frames.size() == 8 && bus->stats().budget_hits == 1);
    bus->poll(); assert(fake_can_frames.empty() && left.currents.size() == 41);
    // Real FlexCAN readMB leaves overrun set after a healthy follow-up frame.
    // Resetting every read must prevent one overrun from counting as two.
    auto overrun = reply(33, 21); overrun.flags.overrun = true;
    const auto overruns_before = bus->stats().overrun;
    fake_can_frames = {overrun, reply(33, 22)};
    bus->poll();
    assert(bus->stats().overrun == overruns_before + 1);
    CAN_message_t reused; reused.flags.overrun = true;
    fake_can_frames.push_back(reply(33, 23));
    assert(bus->read(reused) && !reused.flags.overrun);
    assert(!bus->read(reused) && !reused.flags.overrun);
    assert(fake_can_generic_reads == 0); // Mailbox-only configuration.
    bus->unregister_receiver(&left);
    fake_can_frames.push_back(reply(65, 80)); bus->poll();
    assert(left.currents.size() == 41 && bus->stats().unmatched == 2);
    puts("PASS: actual CAN router, two translation units, interleaved joints, transient faults, malformed frames, bounded drain and sticky overrun reset");
}
