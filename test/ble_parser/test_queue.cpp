#include "BleMessageQueue.h"
#include <cassert>
#include <cstdio>

static BleMessage message(char command, float value = 0.0f)
{
    BleMessage msg;
    msg.command = command;
    msg.is_complete = true;
    msg.expecting = command == 'R' || command == 'f' ? 1 : 0;
    msg.data[0] = value;
    return msg;
}

static void push(char command, float value = 0.0f)
{
    auto msg = message(command, value);
    ble_queue::push(&msg);
}

int main()
{
    ble_queue::clear();
    assert(ble_queue::size() == 0);
    assert(!ble_queue::pop().is_complete);

    // Commands completed in one BLE poll must execute in the GUI's send order.
    push('E'); push('L'); push('R', 0.25f);
    assert(ble_queue::size() == 3);
    assert(ble_queue::check_for(message('E')) == 1);
    assert(ble_queue::pop().command == 'E');
    assert(ble_queue::check_for(message('E')) == 0);
    assert(ble_queue::pop().command == 'L');
    auto preset = ble_queue::pop();
    assert(preset.command == 'R' && preset.data[0] == 0.25f);

    // Exercise ring wraparound and lookup at both ends of the valid range.
    for (unsigned round = 0; round < 4; ++round)
    {
        for (char command = 'a'; command <= 'f'; ++command) push(command);
        for (char command = 'a'; command <= 'c'; ++command)
            assert(ble_queue::pop().command == command);
        push('g'); push('h'); push('i');
        assert(ble_queue::check_for(message('d')) == 1);
        assert(ble_queue::check_for(message('i')) == 1);
        assert(ble_queue::check_for(message('a')) == 0);
        for (char command = 'd'; command <= 'i'; ++command)
            assert(ble_queue::pop().command == command);
        assert(ble_queue::size() == 0);
    }

    // Full queue rejects the incoming command and preserves all older commands.
    for (char command = 'a'; command <= 'i'; ++command) push(command);
    push('z');
    assert(ble_queue::size() == 9);
    assert(ble_queue::check_for(message('z')) == 0);
    for (char command = 'a'; command <= 'i'; ++command)
        assert(ble_queue::pop().command == command);

    // clear() discards previous-link work and resets the ring indices.
    push('E'); push('f', 123.0f);
    ble_queue::clear();
    assert(ble_queue::size() == 0);
    assert(ble_queue::check_for(message('f')) == 0);
    push('w');
    assert(ble_queue::pop().command == 'w');

    ble_queue::push(nullptr);
    BleMessage invalid;
    ble_queue::push(&invalid);
    invalid.is_complete = true;
    invalid.expecting = _max_size + 1;
    ble_queue::push(&invalid);
    assert(ble_queue::size() == 0);
    std::puts("BLE command FIFO production queue tests passed");
}
