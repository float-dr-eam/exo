#ifndef MOTOR_POSITION_H
#define MOTOR_POSITION_H

#include "MotorFeedback.h"

namespace motor_feedback
{
    // A local reference segment, NOT a multi-turn unwrapping algorithm or an
    // anatomical zero. Raw feedback and command coordinates are never changed.
    enum class PositionBreak : uint8_t {
        initial = 1, enabled_changed, feedback_gap, discontinuity, reset_requested,
        invalid_sample, duplicate_time
    };

    struct PositionPoint {
        float relative;
        uint32_t epoch;
        uint32_t received_us;
        bool valid;
    };

    class PositionReference
    {
    public:
        uint32_t epoch = 0;
        float relative = 0.0f;
        float last_delta = 0.0f;
        PositionBreak reason = PositionBreak::initial;

        void invalidate() { _valid = false; _reset_pending = true; }

        // Returns true on a new segment. A boundary's first sample is invalid
        // for differencing; the next consistent sample makes the segment usable.
        bool update(float position, float velocity, bool enabled, uint32_t now_us)
        {
            if (!isfinite(position) || !isfinite(velocity)) {
                invalidate();
                reason = PositionBreak::invalid_sample;
                return false;
            }
            const uint32_t dt = now_us - _last_us;
            last_delta = _received ? position - _last_position : 0.0f;
            PositionBreak next_reason = PositionBreak::initial;
            bool boundary = true;
            if (!_received) next_reason = PositionBreak::initial;
            else if (_reset_pending) next_reason = PositionBreak::reset_requested;
            else if (enabled != _enabled) next_reason = PositionBreak::enabled_changed;
            else if (dt > max_age_us) next_reason = PositionBreak::feedback_gap;
            else if (!dt) next_reason = PositionBreak::duplicate_time;
            // Engineering slack (~20 degrees), not a motor speed/angle limit.
            // Only invalidate the reference; never clip or silently repair P.
            else if (fabsf(last_delta) > 0.35f +
                     fmaxf(fabsf(_last_velocity), fabsf(velocity)) * (float(dt) * 1e-6f))
                next_reason = PositionBreak::discontinuity;
            else boundary = false;

            if (boundary) {
                if (++epoch == 0) ++epoch;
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
            return PositionPoint{relative, epoch, _last_us,
                _valid && _received && uint32_t(now_us - _last_us) <= max_age_us};
        }

    private:
        float _origin = 0.0f, _last_position = 0.0f, _last_velocity = 0.0f;
        uint32_t _last_us = 0;
        bool _received = false, _valid = false, _enabled = false, _reset_pending = false;
    };

    // Call separately per motor. Different motors' epoch numbers are unrelated.
    inline bool position_difference(const PositionPoint& previous, const PositionPoint& current,
                                    float& delta, float& dt_s)
    {
        const uint32_t dt = current.received_us - previous.received_us;
        if (!previous.valid || !current.valid || previous.epoch != current.epoch ||
            !dt || dt > max_age_us) return false;
        delta = current.relative - previous.relative;
        dt_s = float(dt) * 1e-6f;
        return true;
    }
}
#endif
