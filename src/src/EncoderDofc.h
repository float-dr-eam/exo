#ifndef ENCODER_DOFC_H
#define ENCODER_DOFC_H

#include <stdint.h>
#include <stddef.h>
#include <math.h>

namespace encoder_dofc
{
    constexpr uint32_t max_delay_us = 500000;
    constexpr float max_assist_torque_nm = 1.0f;
}

namespace encoder_research
{
    enum class Mode
    {
        off,
        shadow,
        assist
    };

    struct Parameters
    {
        float dofc_gain = 0.0f;
        float delay_ms = 100.0f;
        float filter_ms = 50.0f;
        float max_torque_nm = encoder_dofc::max_assist_torque_nm;

        bool valid() const
        {
            return isfinite(dofc_gain) && dofc_gain >= 0.0f && dofc_gain <= 10.0f &&
                   isfinite(delay_ms) && delay_ms >= 0.0f && delay_ms <= encoder_dofc::max_delay_us / 1000.0f &&
                   isfinite(filter_ms) && filter_ms >= 0.0f && filter_ms <= 500.0f &&
                   isfinite(max_torque_nm) && max_torque_nm >= 0.0f &&
                   max_torque_nm <= encoder_dofc::max_assist_torque_nm;
        }
        bool operator==(const Parameters &other) const
        {
            return dofc_gain == other.dofc_gain && delay_ms == other.delay_ms &&
                   filter_ms == other.filter_ms && max_torque_nm == other.max_torque_nm;
        }
    };
}

// Bilateral torque calculation shared by the shadow and powered hip strategies.
// Actuator permission and dispatch belong to the caller.
namespace encoder_dofc
{
    struct Sample
    {
        float position = 0.0f; // 关节角 rad，方向已由调用方处理。
        float velocity = 0.0f; // 关节角速度 rad/s。
        uint32_t received_us = 0, sequence = 0, epoch = 0;
        bool valid = false;
    };

    struct Config
    {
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

    struct Output
    {
        float left_torque = 0.0f, right_torque = 0.0f;
        float delayed_difference = 0.0f;
        uint32_t received_us = 0;
        bool valid = false, active = false, warmed_up = false; // 是否有效、是否在运动、是否已预热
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

        bool configure(const Config &config)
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
        //dofc的基线算法
        Output update(const Sample &left, const Sample &right, uint32_t now_us)
        {
            // 先验证两侧反馈的新鲜度，再验证左右时间是否足够接近。
            if (!_configured || !usable(left, now_us) || !usable(right, now_us))
            {
                reset();
                return _output;
            }
            const uint32_t left_age = now_us - left.received_us;
            const uint32_t right_age = now_us - right.received_us;
            const uint32_t skew = left_age > right_age ? left_age - right_age : right_age - left_age;
            if (skew > _config.max_pair_skew_us)
            {
                reset();
                return _output;
            }
            const bool boundary = discontinuous(_left, left) || discontinuous(_right, right);
            // epoch、sequence 或时间戳断裂时，延迟历史必须从断点重新开始。
            if (boundary)
                reset();
            ingest(_left, left);
            ingest(_right, right);
            if (!isfinite(_left.filtered) || !isfinite(_right.filtered))
            {
                reset();
                return _output;
            }
            // epoch、数据缺口或时间戳乱序时，不能立即复用旧延迟历史。
            if (boundary)
            {
                // 断点样本只建立新锚点，不立即参与理论力矩计算。
                _have_pair = true;
                _paired_left_sequence = left.sequence;
                _paired_right_sequence = right.sequence;
                _last_pair_us = left_age < right_age ? left.received_us : right.received_us;
                motion(_left_motion, left, _last_pair_us);
                motion(_right_motion, right, _last_pair_us);
                return _output;
            }
            // new_pair 表示当前左右样本是否与上次配对不同，若相同则不推进滤波器或延迟线。
            const bool new_pair = !_have_pair ||
                                  (_left.sequence != _paired_left_sequence && _right.sequence != _paired_right_sequence);
            if (!new_pair)//如果左右样本与上次配对相同，则不推进滤波器或延迟线
            {
                // 重复读取不会推进滤波器或延迟线；但静止超时仍会生效。
                if (_have_motion)
                    apply_gate(now_us);
                return _output;
            }
            //pair_us 记录当前配对时间戳，pair_dt 记录当前配对与上次配对的时间间隔
            const uint32_t pair_us = left_age < right_age ? left.received_us : right.received_us; //取左右样本中较新的时间戳作为配对时间戳
            const uint32_t pair_dt = _have_pair ? uint32_t(pair_us - _last_pair_us) : 0;
            _have_pair = true;
            _last_pair_us = pair_us;
            _paired_left_sequence = _left.sequence;
            _paired_right_sequence = _right.sequence;
            _output.received_us = pair_us; // 记录当前配对时间戳，便于日志输出。

            // 如果关节静止时间超过 history_hold_us，则清除运动状态
            if (_have_motion && uint32_t(pair_us - _last_motion_us) >= _config.history_hold_us)clear_motion();
            const bool left_moving = motion(_left_motion, left, pair_us);
            const bool right_moving = motion(_right_motion, right, pair_us);
            const bool fresh_motion = left_moving || right_moving;
            if (fresh_motion)//如果关节在运动，则更新_last_motion_us和_have_motion，并判断是否支持转向
            {
                _last_motion_us = pair_us;
                _have_motion = true;
                // 最近发生反向且随后完成了一次较大的运动行程时，
                // 到达下一端点时允许使用更长的回零淡出时间。
                _turn_supported = (left_moving && near_turn(_left_motion, pair_us)) ||
                                  (right_moving && near_turn(_right_motion, pair_us));
            }
            if (!_have_motion)
                return _output;
            // 当前左右角度差异：
            //   d(t) = sin(q_right) - sin(q_left)
            // 先写入环形缓冲，再读取 delay_us 之前的 d(t-delay)。
            const Entry newest{pair_us, sinf(_right.filtered) - sinf(_left.filtered)};
            push(newest);
            float delayed = 0.0f;
            _output.warmed_up = delayed_value(newest, delayed);
            apply_gate(now_us);// 计算静止淡出系数 gate，若关节静止，则 gate=0，理论力矩输出为0；若关节在运动，则 gate=1，理论力矩输出为正常值。
            if (!_output.valid)
            {
                _output.delayed_difference = 0.0f;
                return _output;
            }
            _output.delayed_difference = delayed;
            // 默认连续 50 ms 无新运动证据后冻结旧命令；即使换向时稍晚收力，也不让延迟线再加力或反向。
            if (uint32_t(now_us - _last_motion_us) > _config.stop_hold_us / 2)
                return _output;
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
        struct Side
        {
            float filtered = 0.0f;
            uint32_t received_us = 0, sequence = 0, epoch = 0;
            bool received = false;
        };
        struct Entry
        {
            uint32_t time_us;
            float difference;
        };
        struct MotionSide
        {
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
        // motion用于检测关节是否在运动，若关节在运动，则允许DOFC输出理论力矩；若关节静止，则DOFC输出理论力矩为0。
        bool motion(MotionSide &side, const Sample &sample, uint32_t now)
        {
            constexpr uint32_t position_window_us = 250000;
            // 单独的速度持续较大或噪声较大不能证明确实在运动。
            // 还必须验证关节确实沿速度方向产生了位移。
            if (!side.seeded || uint32_t(now - side.anchor_us) > position_window_us)
            {
                if (!side.seeded)
                    side.stroke_start = side.extreme = sample.position;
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
                dq * sample.velocity <= 0.0f)
                return false; // 速度小于阈值，位移小于阈值，位移方向与速度方向不一致，则认为关节没有运动
            const int direction = dq > 0.0f ? 1 : -1;
            if (direction != side.direction)
            {
                side.turned = side.direction && fabsf(side.extreme - side.stroke_start) >= _config.turn_excursion;
                side.turn_us = now;
                side.stroke_start = side.extreme;
                side.direction = direction;
            }
            side.extreme = side.direction > 0 ? fmaxf(side.extreme, sample.position) : fminf(side.extreme, sample.position);
            side.anchor = sample.position;
            side.anchor_us = now;
            return true; // 速度大于阈值，位移大于阈值，位移方向与速度方向一致，则认为关节在运动
        }

        bool near_turn(const MotionSide &side, uint32_t now) const
        {
            return side.turned && uint32_t(now - side.turn_us) <= 2500000u &&
                   fabsf(side.extreme - side.stroke_start) >= _config.turn_excursion;
        }

        void apply_gate(uint32_t now)
        {
            const uint32_t quiet = now - _last_motion_us; // 从最后一次速度和位移共同证实运动算起。
            if (quiet >= _config.history_hold_us)
            {
                clear_motion();
                return;
            }
            const uint32_t stop_us = _turn_supported ? _config.turn_hold_us : _config.stop_hold_us;
            // 普通停顿 50 ms 开始收力；已确认换向时，默认 110 ms 开始收力、200 ms 归零。
            // 只延长已有命令的保持时间，超过 50 ms 后仍禁止延迟输入继续加力。
            const uint32_t fade_us = _turn_supported ? stop_us * 55u / 100u : stop_us / 2;

            /*
            关节静止时，理论力矩输出为零；
            关节运动时，理论力矩输出为正常值；
            关节刚刚静止时，理论力矩输出逐渐衰减为零。
            公式为
            gate = 0, quiet >= stop_us
            gate = 1, quiet <= fade_us
            gate = (stop_us - quiet) / (stop_us - fade_us), fade_us < quiet < stop_us
            */
            _output.gate = quiet >= stop_us ? 0.0f : quiet <= fade_us ? 1.0f
                                                                      : float(stop_us - quiet) / float(stop_us - fade_us);
            _output.active = _output.gate > 0.0f;
            _output.valid = _output.active && _output.warmed_up;
            _output.retaining = !_output.active;
            if (!_output.valid)
            {
                _output.left_torque = _output.right_torque = _output.delayed_difference = 0.0f;
                _fade_limit = 0.0f;
            }
            else if (_output.gate < 1.0f)
            {
                // 静止淡出期间只能减少力矩，延迟输入不能重新触发力矩脉冲。
                // 停止限时优先于运动期间的力矩变化率限制。
                _output.left_torque = clip(_output.left_torque, _fade_limit * _output.gate);
                _output.right_torque = -_output.left_torque;
            }
        }

        static float clip(float value, float magnitude)
        {
            return value < -magnitude ? -magnitude : value > magnitude ? magnitude
                                                                       : value;
        }
        bool usable(const Sample &sample, uint32_t now_us) const
        {
            // epoch=0 表示没有可用的位置参考段。
            return sample.valid && sample.epoch != 0 && isfinite(sample.position) &&
                   isfinite(sample.velocity) && uint32_t(now_us - sample.received_us) <= _config.max_age_us;
        }
        bool discontinuous(const Side &old, const Sample &sample) const
        {
            // 任何非向前的 sequence、重复但时间改变、时间倒退或长间隔，
            // 都不能继续使用旧的延迟历史。
            if (!old.received)
                return false;
            if (old.epoch != sample.epoch)
                return true;
            if (old.sequence == sample.sequence)
                return old.received_us != sample.received_us;
            const uint32_t dt = sample.received_us - old.received_us;
            return !dt || dt > _config.max_age_us || uint32_t(sample.sequence - old.sequence) > 0x7fffffffu;
        }
        void ingest(Side &old, const Sample &sample)
        {
            if (old.received && old.sequence == sample.sequence)
                return;
            if (!old.received || _config.filter_tau_s == 0.0f)
                old.filtered = sample.position;
            else
            {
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
        void push(const Entry &entry)
        {
            if (_count && uint32_t(entry.time_us - recent(0).time_us) < history_spacing_us)
                return;
            _history[_head] = entry;
            _head = (_head + 1) % history_capacity;
            if (_count < history_capacity)
                ++_count;
        }
        const Entry &recent(size_t index) const
        {
            return _history[(_head + history_capacity - 1 - index) % history_capacity];
        }
        bool delayed_value(const Entry &newest, float &value) const
        {
            if (!_config.delay_us)
            {
                value = newest.difference;
                return true;
            }
            if (!_count || uint32_t(newest.time_us - recent(_count - 1).time_us) < _config.delay_us)
                return false;
            size_t lo = 0, hi = _count - 1;
            while (lo < hi)
            {
                const size_t mid = lo + (hi - lo) / 2;
                if (uint32_t(newest.time_us - recent(mid).time_us) < _config.delay_us)
                    lo = mid + 1;
                else
                    hi = mid;
            }
            const Entry &older = recent(lo);
            const Entry &newer = lo ? recent(lo - 1) : newest;
            const uint32_t older_age = newest.time_us - older.time_us;
            const uint32_t newer_age = newest.time_us - newer.time_us;
            const float weight = float(_config.delay_us - newer_age) / float(older_age - newer_age);
            value = newer.difference + weight * (older.difference - newer.difference);
            return true;
        }
    };

    // 影子和实输出使用相同的参数与力矩公式，各自保存滤波和延迟历史。
    class PairedBaseline
    {
        using Parameters = encoder_research::Parameters;
    public:
        //检查左右参数和配对状态，把研究模式参数转换成 Baseline 配置
        Output update(const Sample &left, const Sample &right, const Parameters &lp, const Parameters &rp,
                      bool paired, bool allowed, uint32_t now)
        {
            // 只有双侧模式配对且参数都有效、完全一致时，才使用这组参数计算。
            const bool valid = paired && lp.valid() && lp == rp;
            // 首次配置或参数改变时，将统一参数转换为基线算法所需单位并清空旧历史。
            if (valid && (!_configured || !(lp == _parameters)) && lp.max_torque_nm > 0)
            {
                Config config;
                config.gain = lp.dofc_gain;
                config.delay_us = uint32_t(lp.delay_ms * 1000.0f + 0.5f);
                config.filter_tau_s = lp.filter_ms * 0.001f;
                config.max_torque = lp.max_torque_nm;
                _baseline.configure(config);//使用dofc极限算法
            }
            _configured = valid;
            _parameters = lp;
            // 配置不匹配、当前不允许运行或力矩上限为零时，清掉历史并输出无效结果。
            if (!valid || !allowed || lp.max_torque_nm <= 0)
            {
                _baseline.reset();
                return {};
            }
            // 条件满足时，用同一对左右样本推进滤波、运动门控和延迟力矩计算。
            return _baseline.update(left, right, now);
        }

        bool configured() const { return _configured; }
        void reset()
        {
            _baseline.reset();
            _configured = false;
        }

    private:
        Baseline _baseline; // 本实例独有的滤波器和延迟历史。
        Parameters _parameters; // 上次配置，用于检测参数修改并触发重新配置。
        bool _configured = false; // 最近一次更新时，左右模式和参数是否匹配有效。
    };
    //dofc控制器使用的类
    class BilateralDofc
    {
    public:
        // 判断指定控制轮次是否已经更新过；同一轮的第二侧髋关节可复用结果。未更新返回0
        bool current_pass(uint32_t pass) const { return _have_pass && pass == _pass; }

        // 每轮只更新一次双侧快照和模型输出，避免左右髋分别推进滤波/延迟历史。
        void update(uint32_t pass, const Sample &left, const Sample &right, bool paired,
                    const encoder_research::Parameters &lp, const encoder_research::Parameters &rp,
                    bool allowed, uint32_t now)
        {
            // 同一轮已处理时不重复计算。
            if (current_pass(pass)) return;
            // 轮次不连续表示中间有整轮没有更新 DOFC，不能继续沿用旧延迟历史。
            const bool skipped = _have_pass && uint32_t(pass - _pass) != 1;
            // 助力已开始后，缺轮、左右未配对、许可失效或反馈断续都会锁止双侧输出。
            if (_watching && (skipped || !paired || !allowed || !usable(left, right, now) ||
                              left.epoch != _left.epoch || right.epoch != _right.epoch))
                trip();
            // 即使尚未锁止，缺轮也要清空基线的滤波和延迟历史。
            if (skipped) _model.reset();
            _have_pass = true;
            _pass = pass;
            _paired = paired;
            _left = left;
            _right = right;
            //运行许可是 allowed && !_locked。一旦 _locked == true，许可必为 false
            _out = _model.update(left, right, lp, rp, paired, allowed && !_locked, now);//输出结果
            // 只有模型确实产生有效结果后，后续断续才按运行中故障处理。
            if (_out.valid) _watching = true;
        }

        // 提供当前快照的算法结果及其配置/配对状态。
        const Output& output() const { return _out; }
        bool configured() const { return _model.configured(); }
        bool paired() const { return _paired; }
        // 返回本侧关节力矩；无效输出默认是零。
        float command(bool is_left) const { return is_left ? _out.left_torque : _out.right_torque; }

        // 电机真正发送前复核轮次、结果、锁止、许可和最新左右反馈。
        bool send_permitted(uint32_t pass, const Sample &left, const Sample &right, bool allowed, uint32_t now)
        {
            // 不是本轮有效结果或已锁止时，直接拒绝；反馈/许可在计算后失效则锁止配对。
            if (!current_pass(pass) || !_out.valid || _locked) return false;
            if (allowed && usable(left, right, now) && usable(_left, _right, now) &&
                left.epoch == _left.epoch && right.epoch == _right.epoch) return true;
            trip();
            return false;
        }

        // locked 用于诊断；trip 锁止并清空当前输出，disarm 在暂停/退出试验时重置全部状态。
        bool locked() const { return _locked; }
        void trip() { _locked = true; _out = {}; }
        void disarm()
        {
            _locked = _watching = _have_pass = _paired = false;
            _out = {};
            _model.reset();
        }

    private:
        // 左右样本都必须有效且足够新鲜，两侧到达时间差也不能超过配对上限。
        static bool usable(const Sample &left, const Sample &right, uint32_t now)
        {
            const uint32_t la = now - left.received_us, ra = now - right.received_us;
            const Config limits;
            return left.valid && right.valid && la <= limits.max_age_us && ra <= limits.max_age_us &&
                   (la > ra ? la - ra : ra - la) <= limits.max_pair_skew_us;
        }
        PairedBaseline _model;
        Sample _left{}, _right{}; // 最近一次 update 保存的双侧反馈快照。
        Output _out{}; // 最近一次模型输出，左右髋共用。
        uint32_t _pass = 0; // 最近一次完成更新的控制轮次号。
        // have_pass=是否记录过轮次；paired=当前两侧是否都选 DOFC；
        // watching=是否曾产生有效助力；locked=是否因异常锁止等待 disarm。
        bool _have_pass = false, _paired = false, _watching = false, _locked = false;
    };
}
#endif
