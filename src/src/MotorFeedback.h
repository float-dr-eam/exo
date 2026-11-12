#ifndef MOTOR_FEEDBACK_H
#define MOTOR_FEEDBACK_H

#include <stdint.h>
#include <math.h>

// Feedback is expressed at the module output shaft; external joint gearing
// is applied in Joint.cpp / JointData::telemetry_torque(). MIT command limits
// must never be used to clip received physical values.
namespace motor_feedback
{
    constexpr float pi = 3.14159265358979323846f;
    constexpr uint32_t max_age_us = 100000;//100 ms, 0.1 s
    constexpr float smoothing_time_us = 20000.0f;//20 ms, 0.02 s

    enum class V3Model { ak60_6, ak70_9 };

    struct V3Profile
    {
        uint8_t pole_pairs;
        float internal_ratio;
        // Position is reported in output-shaft degrees by the current AK70
        // firmware. Do not divide it by the internal ratio a second time.
        // Keep this separate from ERPM velocity conversion; AK60 needs a
        // physical output-angle check when that model is used.
        float position_ratio;
    };

    inline V3Profile profile_for(V3Model model)
    {
        return model == V3Model::ak60_6 ? V3Profile{14, 6.0f, 1.0f}
                                      : V3Profile{21, 9.0f, 1.0f};
    }

    inline int32_t signed_be16(const uint8_t* bytes)
    {
        const uint32_t value = (uint32_t(bytes[0]) << 8) | bytes[1];
        return value < 32768 ? int32_t(value) : int32_t(value) - 65536;
    }

    struct Sample { float position; float velocity; float current; };

    inline bool accepts_v3_frame(uint32_t id, uint8_t node_id, uint8_t length,
                                 bool extended, bool remote)
    {
        // 0x29 is the status/position/ERPM/current response. Other V3
        // functions can share a node ID but have a different payload.
        return extended && !remote && length == 8 &&
               id == ((uint32_t(0x29) << 8) | node_id);
    }

    inline bool decode_v3(const uint8_t* bytes, const V3Profile& profile,
                          bool flip, Sample& sample)
    {
        if (!profile.pole_pairs || profile.internal_ratio <= 0.0f || profile.position_ratio <= 0.0f)
            return false;
        const float direction = flip ? -1.0f : 1.0f;
        //位置（Position）为 int16 类型，范围 -32000 到 32000，代表 -3200° 到 3200° 的位置
        sample.position = direction * signed_be16(bytes) * 0.1f * pi / (180.0f * profile.position_ratio);
        
        //速度（Speed）为 int16 类型，范围 -32000 到 32000，代表 -320000 到 320000 rpm 的电气速度；
        sample.velocity = direction * signed_be16(bytes + 2) * 10.0f * 2.0f * pi /
                          (60.0f * profile.pole_pairs * profile.internal_ratio);
        
        //电流（Current）为 int16 类型，数值 -6000 到 6000，代表 -60 到 60 A；
        sample.current = direction * signed_be16(bytes + 4) * 0.01f;
        return true;
    }

    enum class TorqueSource : uint8_t { legacy = 0, sensor = 1, estimated = 2, unavailable = 3 };
    enum class ResponseState : uint8_t { never_received = 0, fresh = 1, stale = 2 };

    struct TorqueEstimate
    {
        bool received = false;
        uint32_t last_us = 0;
        uint32_t sequence = 0;
        float raw = 0.0f;       // Module output torque, N.m, before smoothing.
        float smoothed = 0.0f;

        void update(float current, float kt_output, uint32_t now_us)
        {
            raw = current * kt_output;
            const uint32_t dt = now_us - last_us;
            if (!received || dt > max_age_us)
                smoothed = raw; // First sample / reacquisition has no stale filter state.
            else
                smoothed += (float(dt) / (smoothing_time_us + float(dt))) * (raw - smoothed);//数学公式：y(t) = y(t-1) + (dt / (T + dt)) * (x(t) - y(t-1))
            received = true;
            last_us = now_us;
            ++sequence;
        }

        bool fresh(uint32_t now_us) const
        {
            return received && uint32_t(now_us - last_us) <= max_age_us;
        }

        ResponseState response_state(uint32_t now_us) const
        {
            return !received ? ResponseState::never_received :
                fresh(now_us) ? ResponseState::fresh : ResponseState::stale;
        }
    };

    inline TorqueSource torque_source(bool used, bool sensor, bool fresh)
    {
        return !used ? TorqueSource::unavailable : sensor ? TorqueSource::sensor :
               fresh ? TorqueSource::estimated : TorqueSource::unavailable;
    }

    inline float select_torque(TorqueSource source, float measured, float output_estimate, float external_ratio)
    {
        return source == TorqueSource::sensor ? measured : source == TorqueSource::estimated ?
               output_estimate * external_ratio : 0.0f;
    }
}
#endif
