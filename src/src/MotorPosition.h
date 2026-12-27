#ifndef MOTOR_POSITION_H
#define MOTOR_POSITION_H

#include "MotorFeedback.h"

namespace motor_feedback
{
    // A local reference segment, NOT a multi-turn unwrapping algorithm or an
    // anatomical zero. Raw feedback and command coordinates are never changed.
    enum class PositionBreak : uint8_t
    {
        initial = 1,
        enabled_changed,
        feedback_gap,
        discontinuity,
        reset_requested,
        invalid_sample,
        duplicate_time
    };

    struct PositionPoint
    {
        float relative;       // 这是相对位置，单位是弧度
        uint32_t epoch;       // 这是一个计数器，用于标记位置段的编号
        uint32_t received_us; // 这是接收到数据的时间，单位是微秒
        bool valid;           // 这是一个布尔值，表示位置点是否有效
    };

    class PositionReference
    {
    public:
        uint32_t epoch = 0;
        float relative = 0.0f;
        float last_delta = 0.0f;
        PositionBreak reason = PositionBreak::initial;

        void invalidate()
        {
            _valid = false;
            _reset_pending = true;
        }

        // Returns true on a new segment. A boundary's first sample is invalid
        // for differencing; the next consistent sample makes the segment usable.
        bool update(float position, float velocity, bool enabled, uint32_t now_us)
        {
            if (!isfinite(position) || !isfinite(velocity))
            {
                invalidate();
                reason = PositionBreak::invalid_sample;
                return false;
            }
            const uint32_t dt = now_us - _last_us;
            last_delta = _received ? position - _last_position : 0.0f;
            PositionBreak next_reason = PositionBreak::initial;
            bool boundary = true;
            if (!_received)
                next_reason = PositionBreak::initial;   // 初始化
            else if (_reset_pending)
                next_reason = PositionBreak::reset_requested;   // 重置请求
            else if (enabled != _enabled)
                next_reason = PositionBreak::enabled_changed;   // 使能状态改变
            else if (dt > max_age_us)
                next_reason = PositionBreak::feedback_gap;  // 反馈间隔过大
            else if (!dt)
                next_reason = PositionBreak::duplicate_time;   // 重复时间戳
            // Engineering slack (~20 degrees), not a motor speed/angle limit.
            // Only invalidate the reference; never clip or silently repair P.
            else if (fabsf(last_delta) > 0.35f +
                                             fmaxf(fabsf(_last_velocity), fabsf(velocity)) * (float(dt) * 1e-6f))
                next_reason = PositionBreak::discontinuity;  // 位置不连续
            else
                boundary = false;   //这是正常的情况，没有发生边界变化

            if (boundary)
            {
                if (++epoch == 0)
                    ++epoch;        //epoch = 1, 2, 3, ..., 4294967295, 1, 2, ...
                _origin = position;
                reason = next_reason;
            }
            relative = position - _origin;
            _valid = !boundary;
            _received = true;
            _reset_pending = false;
            _last_position = position;
            _last_velocity = velocity;
            _last_us = now_us;
            _enabled = enabled;
            return boundary;
        }

        PositionPoint point(uint32_t now_us) const
        {
            //处理的时间now_us减去上次接收的时间_last_us小于等于最大允许的时间间隔
            return PositionPoint{relative, epoch, _last_us,_valid && _received && uint32_t(now_us - _last_us) <= max_age_us};
        }

    private:
        float _origin = 0.0f, _last_position = 0.0f, _last_velocity = 0.0f;
        uint32_t _last_us = 0;
        bool _received = false, _valid = false, _enabled = false, _reset_pending = false;
    };

    // 每个电机单独保存 0x29 原始反馈。只给串口诊断用，不改 P、Pr 或位置段。
    struct V3PositionTrace
    {
        struct Frame {
            uint32_t us;
            int16_t pos, speed;  // 未翻转方向的 CAN 原值，单位分别为 0.1° 和 10 eRPM
            bool enabled, overrun;
        };
        Frame before{}, event{}, after{};
        uint32_t last_submit_us = 0, event_submit_us = 0, event_epoch = 0;

        // PE 只在换段时记录。等下一帧到齐再补打 PX，才能看出跳变后是否立即跳回。
        bool observe(const uint8_t *data, uint32_t now_us, bool enabled, bool overrun, uint32_t logged_epoch)
        {
            before = event;
            event = after;
            after = Frame{now_us, int16_t(signed_be16(data)), int16_t(signed_be16(data + 2)), enabled, overrun};
            event_epoch = _pending_epoch;
            event_submit_us = _pending_submit_us;
            _pending_epoch = _have_previous ? logged_epoch : 0;
            _pending_submit_us = last_submit_us;
            _have_previous = true;
            return event_epoch != 0;
        }

    private:
        bool _have_previous = false;
        uint32_t _pending_epoch = 0, _pending_submit_us = 0;
    };

    // Call separately per motor. Different motors' epoch numbers are unrelated.
    //计算两个位置点之间的差异和时间间隔。它接受两个 PositionPoint 对象（previous 和 current），
    //并返回一个布尔值，表示是否成功计算了差异。如果计算成功，它会将位置差异存储在 delta 中，并将时间间隔（以秒为单位）存储在 dt_s 中。
    inline bool position_difference(const PositionPoint &previous, const PositionPoint &current,
                                    float &delta, float &dt_s)
    {
        const uint32_t dt = current.received_us - previous.received_us;
        if (!previous.valid || !current.valid || previous.epoch != current.epoch ||
            !dt || dt > max_age_us)
            return false;
        delta = current.relative - previous.relative;
        dt_s = float(dt) * 1e-6f;
        return true;
    }
}
#endif
