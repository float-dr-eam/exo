#pragma once
#include <stdint.h>
#include <stddef.h>
#include <assert.h>
struct FakeMaster {
    bool done = true;
    uint8_t err = 0;
    uint8_t* buffer = nullptr;
    size_t count = 0, written = 0;
    unsigned starts = 0, begins = 0, ends = 0;
    void begin(uint32_t hz) { assert(hz == 100000); ++begins; end(); }
    void end() { done = true; buffer = nullptr; err = 0; ++ends; }
    bool finished() const { return done; }
    size_t get_bytes_transferred() const { return written; }
    uint8_t error() const { return err; }
    void write_async(uint8_t address, uint8_t* bytes, size_t n, bool stop) {
        assert(done && address == 2 && stop);
        buffer = bytes; count = n; written = 0; done = false; err = 0; ++starts;
    }
    void complete(uint8_t error = 0, size_t n = 28) {
        done = true; err = error; written = n;
    }
};
extern FakeMaster Master, Master1;
