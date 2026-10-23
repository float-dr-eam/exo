#pragma once
#include <cassert>
namespace rtos
{
    class Mutex
    {
    public:
        void lock() { assert(!locked); locked = true; }
        void unlock() { assert(locked); locked = false; }
    private:
        // Single-thread test double detects nested lock and missing unlock;
        // it does not simulate the board scheduler.
        bool locked = false;
    };
}
