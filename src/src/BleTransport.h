#ifndef BLE_TRANSPORT_H
#define BLE_TRANSPORT_H

#include <stdint.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>

// Hardware-independent transport state. All actual BLE calls stay in ExoBLE.cpp.
namespace ble_transport
{
    constexpr size_t chunk_bytes = 19; // Safe even with the default ATT MTU of 23.

    inline uint32_t crc32(const uint8_t* data, size_t length)
    {
        uint32_t crc = 0xffffffffu;
        for (size_t i = 0; i < length; ++i) {
            crc ^= data[i];
            for (unsigned bit = 0; bit < 8; ++bit)
                crc = (crc >> 1) ^ ((crc & 1u) ? 0xedb88320u : 0u);
        }
        return crc ^ 0xffffffffu;
    }

    class Handshake
    {
    public:
        enum class Phase : uint8_t { idle, ready, header, body, awaiting_ack, complete, failed };
        static constexpr uint32_t interval_ms = 20;
        static constexpr uint32_t ack_timeout_ms = 1500;
        // The 25 kB metadata limit needs about 26.4 s at 19 B / 20 ms.
        static constexpr uint32_t attempt_timeout_ms = 40000;
        static constexpr unsigned max_attempts = 3;

        void reset() { *this = Handshake(); }

        // The caller owns body throughout transmission. Length excludes the
        // newline added by this state machine and the HS2 envelope itself.
        bool start(const char* body, size_t length, uint32_t now)
        {
            reset();
            if (!body || !length || length > 24999) {
                _phase = Phase::failed;
                return false;
            }
            _body = body;
            _length = length;
            _crc = crc32(reinterpret_cast<const uint8_t*>(body), length);
            const int count = snprintf(_header, sizeof(_header), "HS2,%lu,%08lX|",
                static_cast<unsigned long>(length), static_cast<unsigned long>(_crc));
            if (count <= 0 || size_t(count) >= sizeof(_header)) {
                _phase = Phase::failed;
                return false;
            }
            _header_length = size_t(count);
            _attempts = 1;
            restart(now);
            return true;
        }

        void poll(uint32_t now)
        {
            if (_phase == Phase::awaiting_ack) {
                if (uint32_t(now - _wait_started) >= ack_timeout_ms)
                    retry(now);
            } else if (sending() && uint32_t(now - _attempt_started) >= attempt_timeout_ms) {
                retry(now);
            }
        }

        bool retry(uint32_t now)
        {
            if (!_body || _attempts >= max_attempts) {
                _phase = Phase::failed;
                return false;
            }
            ++_attempts;
            restart(now);
            return true;
        }

        bool acknowledge(uint32_t crc)
        {
            if (_phase != Phase::awaiting_ack || crc != _crc)
                return false;
            _phase = Phase::complete;
            return true;
        }

        // Calling peek repeatedly never consumes data. Only a successful BLE
        // write may be followed by sent(), so a failed write cannot skip a block.
        size_t peek(uint32_t now, const uint8_t*& data)
        {
            poll(now);
            if (!sending() || uint32_t(now - _last_sent) < interval_ms)
                return 0;
            size_t length = 0;
            if (_phase == Phase::ready) {
                memcpy(_chunk, "READY", 5);
                length = 5;
            } else if (_phase == Phase::header) {
                length = _header_length - _offset;
                if (length > chunk_bytes) length = chunk_bytes;
                memcpy(_chunk, _header + _offset, length);
            } else {
                length = _length + 1 - _offset;
                if (length > chunk_bytes) length = chunk_bytes;
                for (size_t i = 0; i < length; ++i)
                    _chunk[i] = _offset + i == _length ? '\n' : uint8_t(_body[_offset + i]);
            }
            _offered = length;
            data = _chunk;
            return length;
        }

        void sent(uint32_t now)
        {
            if (!_offered || !sending()) return;
            _last_sent = now;
            if (_phase == Phase::ready) {
                _phase = Phase::header;
                _offset = 0;
            } else {
                _offset += _offered;
                if (_phase == Phase::header && _offset == _header_length) {
                    _phase = Phase::body;
                    _offset = 0;
                } else if (_phase == Phase::body && _offset == _length + 1) {
                    _phase = Phase::awaiting_ack;
                    _wait_started = now;
                }
            }
            _offered = 0;
        }

        Phase phase() const { return _phase; }
        unsigned attempts() const { return _attempts; }
        uint32_t checksum() const { return _crc; }
        bool complete() const { return _phase == Phase::complete; }

    private:
        bool sending() const { return _phase == Phase::ready || _phase == Phase::header || _phase == Phase::body; }
        void restart(uint32_t now)
        {
            _phase = Phase::ready;
            _offset = _offered = 0;
            _attempt_started = now;
            _last_sent = now - interval_ms;
        }
        Phase _phase = Phase::idle;
        const char* _body = nullptr;
        size_t _length = 0, _header_length = 0, _offset = 0, _offered = 0;
        unsigned _attempts = 0;
        uint32_t _crc = 0, _last_sent = 0, _attempt_started = 0, _wait_started = 0;
        char _header[32] = {};
        uint8_t _chunk[chunk_bytes] = {};
    };

    // 只计有数据待发却发不出去的时间。无数据时空闲不算断流，超时后本次连接不再恢复许可。
    class TxProgress
    {
    public:
        void reset() { _waiting = _tripped = false; }
        void blocked(uint32_t now) {
            if (!_waiting) { _since = now; _waiting = true; }
        }
        void sent() { _waiting = false; }
        bool check(uint32_t now) {
            if (_waiting && uint32_t(now - _since) >= 350) _tripped = true;
            return _tripped;
        }
        bool tripped() const { return _tripped; }
    private:
        bool _waiting = false, _tripped = false;
        uint32_t _since = 0;
    };

    class Notifications
    {
    public:
        static constexpr size_t max_frame_bytes = 224; // 16 values, each <=12 digits, plus framing.
        static constexpr unsigned capacity = 4;
        void reset() { _head = _count = 0; _offset = 0; }

        bool enqueue(const uint8_t* bytes, size_t length, bool realtime, bool ack = false)
        {
            if (!bytes || !length || length > max_frame_bytes || _count == capacity)
                return false;
            // 双侧改参会连续返回两帧。波形和电源状态各占一帧时仍能接住左右回执。
            if (!ack && _count >= capacity - 2) {
                unsigned ordinary = 0;
                for (unsigned i = 0; i < _count; ++i)
                    if (!_frames[(_head + i) % capacity].reply) ++ordinary;
                if (ordinary >= capacity - 2) return false;
            }
            // One live frame at a time. Never overwrite a half-transmitted frame.
            if (realtime) {
                for (unsigned i = 0; i < _count; ++i)
                    if (_frames[(_head + i) % capacity].realtime) return false;
            }
            // 改参回执可以排在未发送的波形前面，已发了一半的波形必须发完。
            unsigned pos = _count;
            if (ack) {
                for (unsigned i = _offset ? 1 : 0; i < _count; ++i) {
                    if (_frames[(_head + i) % capacity].realtime) { pos = i; break; }//找到第一个实时波形时，将 ACK 插入它前面
                }
                for (unsigned i = _count; i > pos; --i)
                    _frames[(_head + i) % capacity] = _frames[(_head + i - 1) % capacity];//向后搬运通知，为 ACK 腾位置
            }
            Frame& frame = _frames[(_head + pos) % capacity];//取得插入位置
            memcpy(frame.bytes, bytes, length);//拷贝数据
            frame.length = length;
            frame.realtime = realtime;
            frame.reply = ack;
            ++_count;
            return true;
        }

        size_t peek(const uint8_t*& bytes) const
        {
            if (!_count) return 0;
            const Frame& frame = _frames[_head];
            bytes = frame.bytes + _offset;
            const size_t left = frame.length - _offset;
            return left > chunk_bytes ? chunk_bytes : left;
        }

        bool sent(size_t length)
        {
            if (!_count) return false;
            const size_t remaining = _frames[_head].length - _offset;
            if (!length || length > chunk_bytes || length > remaining) return false;
            _offset += length;
            if (_offset != _frames[_head].length) return false;
            _head = (_head + 1) % capacity;
            --_count;
            _offset = 0;
            return true;
        }
        unsigned size() const { return _count; }
        bool sending_reply() const { return _count && _frames[_head].reply; }

    private:
        struct Frame { uint8_t bytes[max_frame_bytes]; size_t length = 0; bool realtime = false, reply = false; };
        Frame _frames[capacity];
        unsigned _head = 0, _count = 0;
        size_t _offset = 0;
    };
}
#endif
