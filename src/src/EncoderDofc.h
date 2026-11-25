#ifndef ENCODER_DOFC_H
#define ENCODER_DOFC_H

#include <stdint.h>
#include <stddef.h>
#include <math.h>

// 仅用于研究的延迟输出反馈。返回的 torque 都是理论量；
// 本模块没有电机/Arduino 接口，检测到周期运动也不等于确认了步态。
namespace encoder_dofc
{
    constexpr uint32_t max_delay_us = 500000;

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
        uint32_t turn_hold_us = 200000;
        uint32_t history_hold_us = 650000;
        float activity_displacement = 0.018f;
        float turn_excursion = 0.10f;
        float max_torque = 1.0f;
        float max_slew_nm_s = 5.0f;
    };

    struct Output {
        float left_torque = 0.0f, right_torque = 0.0f;
        float delayed_difference = 0.0f;
        uint32_t received_us = 0;
        bool valid = false, active = false, warmed_up = false;// 是否有效、是否在运动、是否已预热
        bool retaining = false;
        float gate = 0.0f;
    };

    class Baseline
    {
    public:
        // 提交到历史中的样本最少相隔 5 ms；即使输入频率为 500 Hz，
        // 环形历史填满后也至少覆盖 635 ms。最新左右样本始终单独保存，
        // 用于零延迟、短延迟和延迟插值。
        static const size_t history_capacity = 128;
        static constexpr uint32_t history_spacing_us = 5000;
        static_assert((history_capacity - 1) * history_spacing_us >= max_delay_us,
                      "DOFC delay must fit committed history");

        bool configure(const Config& config)
        {
            // 配置非法时保持不可用；configure 也会清空旧的滤波和延迟历史。
            _config = config;
            _configured = isfinite(config.gain) && config.gain >= 0.0f && isfinite(config.filter_tau_s) &&
                config.filter_tau_s >= 0.0f && config.delay_us <= max_delay_us &&
                config.max_age_us > 0 && config.max_age_us <= 1000000u &&
                config.max_pair_skew_us <= config.max_age_us &&
                isfinite(config.activity_velocity) && config.activity_velocity > 0.0f &&
                config.stop_hold_us > 0 && config.turn_hold_us >= config.stop_hold_us &&
                config.history_hold_us > config.turn_hold_us && config.history_hold_us <= 1000000u &&
                isfinite(config.activity_displacement) && config.activity_displacement > 0.0f &&
                isfinite(config.turn_excursion) && config.turn_excursion >= config.activity_displacement &&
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
            _turn_supported = false;
            _left_motion = MotionSide{};
            _right_motion = MotionSide{};
            _fade_limit = 0.0f;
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
            // epoch、数据缺口或时间戳乱序时，不能立即复用旧延迟历史。
            if (boundary) {
                // 断点样本只建立新锚点，不立即参与理论力矩计算。
                _have_pair = true;
                _paired_left_sequence = left.sequence;
                _paired_right_sequence = right.sequence;
                _last_pair_us = left_age < right_age ? left.received_us : right.received_us;
                motion(_left_motion, left, _last_pair_us);
                motion(_right_motion, right, _last_pair_us);
                return _output;
            }

            const bool new_pair = !_have_pair ||
                (_left.sequence != _paired_left_sequence && _right.sequence != _paired_right_sequence);
            if (!new_pair) {
                // 重复读取不会推进滤波器或延迟线；但静止超时仍会生效。
                if (_have_motion) apply_gate(now_us);
                return _output;
            }
            const uint32_t pair_us = left_age < right_age ? left.received_us : right.received_us;// 取较新的时间戳作为配对时间，保证延迟历史的时间顺序。
            const uint32_t pair_dt = _have_pair ? uint32_t(pair_us - _last_pair_us) : 0;
            _have_pair = true;
            _last_pair_us = pair_us;
            _paired_left_sequence = _left.sequence;
            _paired_right_sequence = _right.sequence;
            _output.received_us = pair_us;// 记录当前配对时间戳，便于日志输出。

            if (_have_motion && uint32_t(pair_us - _last_motion_us) >= _config.history_hold_us)
                clear_motion();
            const bool left_moving = motion(_left_motion, left, pair_us);
            const bool right_moving = motion(_right_motion, right, pair_us);
            const bool fresh_motion = left_moving || right_moving;
            if (fresh_motion) {
                _last_motion_us = pair_us;
                _have_motion = true;
                // 最近发生反向且随后完成了一次较大的运动行程时，
                // 到达下一端点时允许使用更长的回零淡出时间。
                _turn_supported = (left_moving && near_turn(_left_motion, pair_us)) ||
                                  (right_moving && near_turn(_right_motion, pair_us));
            }
            if (!_have_motion) return _output;
            // 当前左右角度差异：
            //   d(t) = sin(q_right) - sin(q_left)
            // 先写入环形缓冲，再读取 delay_us 之前的 d(t-delay)。
            const Entry newest{pair_us, sinf(_right.filtered) - sinf(_left.filtered)};
            push(newest);
            float delayed = 0.0f;
            _output.warmed_up = delayed_value(newest, delayed);
            apply_gate(now_us);
            if (!_output.valid) {
                _output.delayed_difference = 0.0f;
                return _output;
            }
            _output.delayed_difference = delayed;
            if (_output.gate < 1.0f) return _output; // 静止淡出：只衰减最后一次力矩，不产生新力矩脉冲。
            // 理论左右力矩大小相等、方向相反：
            //   tau_left  = clip(gain * d_delayed)
            //   tau_right = -tau_left
            const float target = clip(_config.gain * delayed, _config.max_torque);
            const float step = _config.max_slew_nm_s * (float(pair_dt) * 1e-6f);
            _output.left_torque += clip(target - _output.left_torque, step);
            _output.right_torque = -_output.left_torque;
            _fade_limit = fabsf(_output.left_torque);
            return _output;
        }

    private:
        struct Side {
            float filtered = 0.0f;
            uint32_t received_us = 0, sequence = 0, epoch = 0;
            bool received = false;
        };
        struct Entry { uint32_t time_us; float difference; };
        struct MotionSide {
            bool seeded = false, turned = false;
            uint32_t anchor_us = 0, turn_us = 0;
            float anchor = 0.0f, stroke_start = 0.0f, extreme = 0.0f;
            int direction = 0;
        };
        Config _config;
        bool _configured = true;
        Side _left, _right;
        Output _output;
        Entry _history[history_capacity];
        size_t _head = 0, _count = 0;
        uint32_t _paired_left_sequence = 0, _paired_right_sequence = 0;
        uint32_t _last_pair_us = 0, _last_motion_us = 0;
        bool _have_pair = false, _have_motion = false;
        bool _turn_supported = false;
        float _fade_limit = 0.0f;
        MotionSide _left_motion, _right_motion;
        //motion用于检测关节是否在运动，若关节在运动，则允许DOFC输出理论力矩；若关节静止，则DOFC输出理论力矩为0。
        bool motion(MotionSide& side, const Sample& sample, uint32_t now)
        {
            constexpr uint32_t position_window_us = 250000;
            // 单独的速度持续较大或噪声较大不能证明确实在运动。
            // 还必须验证关节确实沿速度方向产生了位移。
            if (!side.seeded || uint32_t(now - side.anchor_us) > position_window_us) {
                if (!side.seeded) side.stroke_start = side.extreme = sample.position;
                side.seeded = true;
                side.anchor = sample.position;
                side.anchor_us = now;
                return false;
            }
            const float threshold_scale = _output.active ? 0.5f : 1.0f;
            const float velocity = _config.activity_velocity * threshold_scale;
            // 保留的运动历史重新开始时可以使用较低的位移门槛，
            // 但仍要求速度达到完整的进入运动门槛。
            const float displacement = _config.activity_displacement * (_have_motion ? 0.5f : 1.0f);
            const float dq = sample.position - side.anchor;
            if (fabsf(sample.velocity) < velocity || fabsf(dq) < displacement ||
                dq * sample.velocity <= 0.0f) return false;//速度小于阈值，位移小于阈值，位移方向与速度方向不一致，则认为关节没有运动
            const int direction = dq > 0.0f ? 1 : -1;
            if (direction != side.direction) {
                side.turned = side.direction && fabsf(side.extreme - side.stroke_start) >= _config.turn_excursion;
                side.turn_us = now;
                side.stroke_start = side.extreme;
                side.direction = direction;
            }
            side.extreme = side.direction > 0 ? fmaxf(side.extreme, sample.position) :
                                                fminf(side.extreme, sample.position);
            side.anchor = sample.position;
            side.anchor_us = now;
            return true;//速度大于阈值，位移大于阈值，位移方向与速度方向一致，则认为关节在运动
        }

        bool near_turn(const MotionSide& side, uint32_t now) const
        {
            return side.turned && uint32_t(now - side.turn_us) <= 2500000u &&
                fabsf(side.extreme - side.stroke_start) >= _config.turn_excursion;
        }

        void apply_gate(uint32_t now)
        {
            const uint32_t quiet = now - _last_motion_us;
            if (quiet >= _config.history_hold_us) {
                clear_motion();
                return;
            }
            const uint32_t stop_us = _turn_supported ? _config.turn_hold_us : _config.stop_hold_us;
            const uint32_t fade_us = _turn_supported ? _config.stop_hold_us / 2 : stop_us / 2;
            _output.gate = quiet >= stop_us ? 0.0f : quiet <= fade_us ? 1.0f :
                float(stop_us - quiet) / float(stop_us - fade_us);
            _output.active = _output.gate > 0.0f;
            _output.valid = _output.active && _output.warmed_up;
            _output.retaining = !_output.active;
            if (!_output.valid) {
                _output.left_torque = _output.right_torque = _output.delayed_difference = 0.0f;
                _fade_limit = 0.0f;
            } else if (_output.gate < 1.0f) {
                // 静止淡出期间只能减少力矩，延迟输入不能重新触发力矩脉冲。
                // 停止限时优先于运动期间的力矩变化率限制。
                _output.left_torque = clip(_output.left_torque, _fade_limit * _output.gate);
                _output.right_torque = -_output.left_torque;
            }
        }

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
                // 凸组合形式先分别加权，避免有限值但符号相反的相减运算溢出。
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
            _turn_supported = false;
            _left_motion = MotionSide{};
            _right_motion = MotionSide{};
            _fade_limit = 0.0f;
            // 输入无效或运动停止时立即清零理论力矩；
            // 力矩变化率限制只作用于有效且仍处于运动状态的结果。
            _output.left_torque = _output.right_torque = _output.delayed_difference = 0.0f;
            _output.active = _output.warmed_up = _output.valid = false;
            _output.retaining = false;
            _output.gate = 0.0f;
        }
        void push(const Entry& entry)
        {
            if (_count && uint32_t(entry.time_us - recent(0).time_us) < history_spacing_us) return;
            _history[_head] = entry;
            _head = (_head + 1) % history_capacity;
            if (_count < history_capacity) ++_count;
        }
        const Entry& recent(size_t index) const
        {
            return _history[(_head + history_capacity - 1 - index) % history_capacity];
        }
        bool delayed_value(const Entry& newest, float& value) const
        {
            if (!_config.delay_us) { value = newest.difference; return true; }
            if (!_count || uint32_t(newest.time_us - recent(_count - 1).time_us) < _config.delay_us)
                return false;
            size_t lo = 0, hi = _count - 1;
            while (lo < hi) {
                const size_t mid = lo + (hi - lo) / 2;
                if (uint32_t(newest.time_us - recent(mid).time_us) < _config.delay_us) lo = mid + 1;
                else hi = mid;
            }
            const Entry& older = recent(lo);
            const Entry& newer = lo ? recent(lo - 1) : newest;
            const uint32_t older_age = newest.time_us - older.time_us;
            const uint32_t newer_age = newest.time_us - newer.time_us;
            const float weight = float(_config.delay_us - newer_age) / float(older_age - newer_age);
            value = newer.difference + weight * (older.difference - newer.difference);
            return true;
        }
    };
}
#endif
