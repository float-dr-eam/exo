#include "Arduino.h"
#include "BleMessageQueue.h"
#include "Logger.h"

#if defined(ARDUINO_ARDUINO_NANO33BLE) | defined(ARDUINO_NANO_RP2040_CONNECT)
#include "mbed.h"
#include "rtos.h"
static rtos::Mutex queue_mutex;
#endif

namespace
{
    // Preserve the old effective capacity: its 10-slot array reserved index 0.
    constexpr int capacity = 9;
    BleMessage queue[capacity];
    int head = 0;
    int count = 0;
    uint32_t rejected_full = 0;
    const BleMessage empty_message;

    // Operations below never call another public queue function while locked.
    struct QueueLock
    {
        QueueLock()
        {
            #if defined(ARDUINO_ARDUINO_NANO33BLE) | defined(ARDUINO_NANO_RP2040_CONNECT)
            queue_mutex.lock();
            #endif
        }
        ~QueueLock()
        {
            #if defined(ARDUINO_ARDUINO_NANO33BLE) | defined(ARDUINO_NANO_RP2040_CONNECT)
            queue_mutex.unlock();
            #endif
        }
    };
}

BleMessage ble_queue::pop()
{
    const QueueLock lock;
    if (!count)
        return empty_message;
    const BleMessage msg = queue[head];
    head = (head + 1) % capacity;
    --count;
    return msg;
}

void ble_queue::push(BleMessage* msg)
{
    if (!msg || !msg->is_complete || msg->expecting < 0 || msg->expecting > _max_size)
    {
        logger::println("BleMessageQueue::push rejected invalid message", LogLevel::Warn);
        return;
    }
    const QueueLock lock;
    if (count == capacity)
    {
        // Never overwrite or move an older command to make room for a new one.
        ++rejected_full;
        logger::print("BleMessageQueue::push full; incoming command rejected, total=", LogLevel::Warn);
        logger::println(rejected_full, LogLevel::Warn);
        return;
    }
    queue[(head + count) % capacity].copy(msg);
    ++count;
}

int ble_queue::size()
{
    const QueueLock lock;
    return count;
}

int ble_queue::check_for(BleMessage msg)
{
    const QueueLock lock;
    int found = 0;
    for (int i = 0; i < count; ++i)
        found += BleMessage::matching(queue[(head + i) % capacity], msg);
    return found;
}

void ble_queue::clear()
{
    const QueueLock lock;
    head = count = 0;
}
