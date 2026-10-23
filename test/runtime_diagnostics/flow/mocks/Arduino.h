#pragma once
#include <stdint.h>
#include <stddef.h>
#include <string>
#include <algorithm>
#include <cstring>
extern uint32_t fake_millis;
inline uint32_t millis() { return fake_millis; }
class Print {
public:
    virtual ~Print() {}
    virtual size_t write(uint8_t) = 0;
    virtual size_t write(const uint8_t* bytes, size_t count) {
        for (size_t i = 0; i < count; ++i) write(bytes[i]);
        return count;
    }
    size_t println(const char* text) {
        size_t size = strlen(text);
        write(reinterpret_cast<const uint8_t*>(text), size);
        write(uint8_t('\n'));
        return size + 1;
    }
};
struct FakeSerial {
    bool connected = false;
    int available = 0;
    unsigned writes = 0;
    size_t largest_write = 0;
    std::string output;
    explicit operator bool() const { return connected; }
    int availableForWrite() const { return available; }
    size_t write(const uint8_t* bytes, size_t count) {
        ++writes;
        largest_write = std::max(largest_write, count);
        output.append(reinterpret_cast<const char*>(bytes), count);
        return count;
    }
};
struct FakeCrash {
    bool present = true;
    unsigned captures = 0;
    uint32_t crumbs[2] = {};
    explicit operator bool() const { return present; }
    size_t printTo(Print& sink) {
        ++captures;
        for (unsigned i = 0; i < 2000; ++i) sink.write(uint8_t('X'));
        present = false;
        return 1;
    }
    void breadcrumb(unsigned slot, unsigned value) { crumbs[slot - 1] = value; }
};
extern FakeSerial Serial;
extern FakeCrash CrashReport;
