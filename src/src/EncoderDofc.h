#ifndef ENCODER_DOFC_H
#define ENCODER_DOFC_H

#include <stdint.h>
#include <stddef.h>
#include <math.h>

// 仅用于研究的延迟输出反馈。返回的 torque 都是理论量；
// 本模块没有电机/Arduino 接口，检测到周期运动也不等于确认了步态。
namespace encoder_dofc
{
    struct Sample {
        float position = 0.0f; // 关节角 rad，方向已由调用方处理。
        float velocity = 0.0f; // 关节角速度 rad/s。
        uint32_t received_us = 0, sequence = 0, epoch = 0;
        bool valid = false;
    };

    struct Config {
        // 初始研究参数，不是已经调参或验收过的助力参数。
        float gain = 0.0f;
        float filter_tau_s = 0.05f;
        uint32_t delay_us = 100000;
        uint32_t max_age_us = 100000;
        uint32_t max_pair_skew_us = 40000;
        float activity_velocity = 0.05f;
        uint32_t stop_hold_us = 100000;
        float max_torque = 1.0f;
        float max_slew_nm_s = 5.0f;
    };

    struct Output {
        float left_torque = 0.0f, right_torque = 0.0f;
        float delayed_difference = 0.0f;
        uint32_t received_us = 0;
        bool valid = false, active = false, warmed_up = false;
    };

    class Baseline
    {
    public:
        // 保存 128 个左右配对样本；历史不足以满足完整延迟时，输出无效，
        // 不会悄悄缩短延迟。
        static const size_t history_capacity = 128;

        bool configure(const Config& config)
        {
            // 配置非法时保持不可用；configure 也会清空旧的滤波和延迟历史。
            _config = config;
            _configured = isfinite(config.gain) && isfinite(config.filter_tau_s) &&
                config.filter_tau_s >= 0.0f && config.delay_us <= 2000000u &&
                config.max_age_us > 0 && config.max_age_us <= 1000000u &&
                config.max_pair_skew_us <= config.max_age_us &&
                isfinite(config.activity_velocity) && config.activity_velocity > 0.0f &&
                config.stop_hold_us > 0 && config.stop_hold_us <= config.max_age_us &&
                isfinite(config.max_torque) && config.max_torque > 0.0f &&
                isfinite(config.max_slew_nm_s) && config.max_slew_nm_s > 0.0f;
            reset();
            return _configured;
        }

        void reset()
        {
            _left = Side{};
            _right = Side{};
            _output = Output{};
            _head = _count = 0;
            _paired_left_sequence = _paired_right_sequence = 0;
            _have_pair = _have_motion = false;
            _last_pair_us = _last_motion_us = 0;
        }

        Output update(const Sample& left, const Sample& right, uint32_t now_us)
        {
            // 先验证两侧反馈的新鲜度，再验证左右时间是否足够接近。
            if (!_configured || !usable(left, now_us) || !usable(right, now_us)) {
                reset();
                return _output;
            }
            const uint32_t left_age = now_us - left.received_us;
            const uint32_t right_age = now_us - right.received_us;
            const uint32_t skew = left_age > right_age ? left_age - right_age : right_age - left_age;
            if (skew > _config.max_pair_skew_us) {
                reset();
                return _output;
            }
            const bool boundary = discontinuous(_left, left) || discontinuous(_right, right);
            // epoch、sequence 或时间戳断裂时，延迟历史必须从断点重新开始。
            if (boundary) reset();
            ingest(_left, left);
            ingest(_right, right);
            if (!isfinite(_left.filtered) || !isfinite(_right.filtered)) {
                reset();
                return _output;
            }
            // An epoch/gap/reordered timestamp cannot immediately reuse history.
            if (boundary) {
                // 断点样本只建立新锚点，不立即参与理论力矩计算。
                _have_pair = true;
                _paired_left_sequence = left.sequence;
                _paired_right_sequence = right.sequence;
                _last_pair_us = left_age < right_age ? left.received_us : right.received_us;
                return _output;
            }

            const bool new_pair = !_have_pair ||
                (_left.sequence != _paired_left_sequence && _right.sequence != _paired_right_sequence);
            if (!new_pair) {
                // 重复读取不会推进滤波器或延迟线；但静止超时仍会生效。
                if (_have_motion && uint32_t(now_us - _last_motion_us) >= _config.stop_hold_us)
                    clear_motion();
                return _output;
            }
            const uint32_t pair_us = left_age < right_age ? left.received_us : right.received_us;
            const uint32_t pair_dt = _have_pair ? uint32_t(pair_us - _last_pair_us) : 0;
            _have_pair = true;
            _last_pair_us = pair_us;
            _paired_left_sequence = _left.sequence;
            _paired_right_sequence = _right.sequence;
            _output.received_us = pair_us;

            if (fmaxf(fabsf(left.velocity), fabsf(right.velocity)) >= _config.activity_velocity) {
                _last_motion_us = pair_us;
                _have_motion = true;
            }
            if (!_have_motion || uint32_t(pair_us - _last_motion_us) >= _config.stop_hold_us) {
                // 没有持续运动时，理论输出立即失效并清空历史。
                clear_motion();
                return _output;
            }
            _output.active = true;
            // 当前左右角度差异：
            //   d(t) = sin(q_right) - sin(q_left)
            // 先写入环形缓冲，再读取 delay_us 之前的 d(t-delay)。
            push(pair_us, sinf(_right.filtered) - sinf(_left.filtered));
            float delayed = 0.0f;
            _output.warmed_up = delayed_value(pair_us, delayed);
            _output.valid = _output.warmed_up;
            if (!_output.valid) {
                _output.left_torque = _output.right_torque = _output.delayed_difference = 0.0f;
                return _output;
            }
            _output.delayed_difference = delayed;
            // 理论左右力矩大小相等、方向相反：
            //   tau_left  = clip(gain * d_delayed)
            //   tau_right = -tau_left
            const float target = clip(_config.gain * delayed, _config.max_torque);
            const float step = _config.max_slew_nm_s * (float(pair_dt) * 1e-6f);
            _output.left_torque += clip(target - _output.left_torque, step);
            _output.right_torque = -_output.left_torque;
            return _output;
        }

    private:
        struct Side {
            float filtered = 0.0f;
            uint32_t received_us = 0, sequence = 0, epoch = 0;
            bool received = false;
        };
        struct Entry { uint32_t time_us; float difference; };
        Config _config;
        bool _configured = true;
        Side _left, _right;
        Output _output;
        Entry _history[history_capacity];
        size_t _head = 0, _count = 0;
        uint32_t _paired_left_sequence = 0, _paired_right_sequence = 0;
        uint32_t _last_pair_us = 0, _last_motion_us = 0;
        bool _have_pair = false, _have_motion = false;

        static float clip(float value, float magnitude)
        {
            return value < -magnitude ? -magnitude : value > magnitude ? magnitude : value;
        }
        bool usable(const Sample& sample, uint32_t now_us) const
        {
            // epoch=0 表示没有可用的位置参考段。
            return sample.valid && sample.epoch != 0 && isfinite(sample.position) &&
                isfinite(sample.velocity) && uint32_t(now_us - sample.received_us) <= _config.max_age_us;
        }
        bool discontinuous(const Side& old, const Sample& sample) const
        {
            // 任何非向前的 sequence、重复但时间改变、时间倒退或长间隔，
            // 都不能继续使用旧的延迟历史。
            if (!old.received) return false;
            if (old.epoch != sample.epoch) return true;
            if (old.sequence == sample.sequence) return old.received_us != sample.received_us;
            const uint32_t dt = sample.received_us - old.received_us;
            return !dt || dt > _config.max_age_us || uint32_t(sample.sequence - old.sequence) > 0x7fffffffu;
        }
        void ingest(Side& old, const Sample& sample)
        {
            if (old.received && old.sequence == sample.sequence) return;
            if (!old.received || _config.filter_tau_s == 0.0f) old.filtered = sample.position;
            else {
                const float dt = float(uint32_t(sample.received_us - old.received_us)) * 1e-6f;
                const float alpha = -expm1f(-dt / _config.filter_tau_s);
                // 连续时间一阶低通：alpha = 1 - exp(-dt/tau)。
                // Convex form avoids an overflowing subtraction between
                // finite, opposite-sign inputs before weighting the step.
                old.filtered = (1.0f - alpha) * old.filtered + alpha * sample.position;
            }
            old.received_us = sample.received_us;
            old.sequence = sample.sequence;
            old.epoch = sample.epoch;
            old.received = true;
        }
        void clear_motion()
        {
            _head = _count = 0;
            _have_motion = false;
            // Invalid/stopped input cancels theoretical torque immediately;
            // the slew limiter applies only to otherwise valid active results.
            _output.left_torque = _output.right_torque = _output.delayed_difference = 0.0f;
            _output.active = _output.warmed_up = _output.valid = false;
        }
        void push(uint32_t time_us, float difference)
        {
            // 环形缓冲覆盖最旧数据，保证内存固定且无需动态分配。
            _history[_head] = Entry{time_us, difference};
            _head = (_head + 1) % history_capacity;
            if (_count < history_capacity) ++_count;
        }
        bool delayed_value(uint32_t now_us, float& value) const
        {
            // 在延迟目标两侧的历史样本之间线性插值，得到精确的
            // d(now - delay_us)；若历史不够，则返回 false。
            const Entry* newer = nullptr;
            for (size_t i = 0; i < _count; ++i) {
                const Entry& entry = _history[(_head + history_capacity - 1 - i) % history_capacity];
                const uint32_t age = now_us - entry.time_us;
                if (age == _config.delay_us) { value = entry.difference; return true; }
                if (age > _config.delay_us) {
                    if (!newer) return false;
                    const uint32_t newer_age = now_us - newer->time_us;
                    const float weight = float(_config.delay_us - newer_age) / float(age - newer_age);
                    value = newer->difference + weight * (entry.difference - newer->difference);
                    return true;
                }
                newer = &entry;
            }
            return false;
        }
    };
}
#endif
