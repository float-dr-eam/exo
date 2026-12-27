#ifndef ENCODER_GAIT_ESTIMATOR_H
#define ENCODER_GAIT_ESTIMATOR_H

#include <stdint.h>
#include <math.h>

// 只用当前及过去的编码器数据估计相位；每个关节和位置段使用独立实例。
// 相位有效不代表正在行走，也不代表执行器获准输出。
namespace encoder_gait
{
    constexpr float pi = 3.14159265358979323846f;
    constexpr float two_pi = 2.0f * pi;

    // 旧 GC 作为串口 old/ocy 对照。新版 GC 从 EncoderResearch.h 进入 EncoderAnglePhase.h。
    // 运动学相位可随测量反向变化；控制相位只累计可信的正向进度。
    // 它需要估计器确认峰值和有效运动段，不自行判断是否正在行走。
    class ControlPhase
    {
    public:
        void invalidate() { _valid = false; }
        bool valid() const { return _valid; }
        float phase() const { return _valid ? _phase : 0.0f; }
        uint32_t cycles() const { return _cycles; }

        // phase_rad 是估计出的运动学相位，不是原始关节角度。
        void update(float phase_rad, float frequency, float dt_s, bool gait_valid,
                    bool confirmed_peak, bool live_peak)
        {
            if (!gait_valid || !isfinite(phase_rad)) { invalidate(); return; }

            // 失效后的第一个合格正峰只建立起点，下一圈连续跟踪到正峰时才计数。
            if (!_valid) {
                if (confirmed_peak) anchor(phase_rad);
                return;
            }

            float delta = phase_rad - _previous;
            if (delta > pi) delta -= two_pi;
            if (delta < -pi) delta += two_pi;
            _previous = phase_rad;

            const float max_step = 0.14f + 2.5f * two_pi * frequency * dt_s;
            _travel += delta;
            if (fabsf(delta) > max_step || _high - _travel > 0.35f || _travel > 1.30f * two_pi) {
                invalidate();
                return;
            }

            // 小幅回退时保持已发布的相位，避免控制相位来回抖动。
            if (_travel > _high) {
                _phase += _travel - _high;  //更新控制相位
                if (_phase >= two_pi) _phase -= two_pi;
                _high = _travel;
            }

            // 行程足够且再次经过峰值才完成一圈；只有实时峰值计入周期数。
            if (confirmed_peak && _travel >= 0.75f * two_pi) {
                if (live_peak) ++_cycles;
                _travel -= _high;
                _high = 0.0f;
            }
        }

    private:
        void anchor(float phase_rad)
        {
            _valid = true;
            _previous = _phase = phase_rad;
            _travel = _high = 0.0f;
        }

        bool _valid = false;
        //前一个相位，当前相位，累计行程，最大行程
        float _previous = 0.0f, _phase = 0.0f, _travel = 0.0f, _high = 0.0f;
        uint32_t _cycles = 0;
    };

    //状态：无效、静止、获取中、周期性
    enum class State : uint8_t { invalid = 0, stationary = 1, acquiring = 2, periodic = 3 };

    struct Input
    {
        float position;           // 关节角，rad。
        float velocity;           // 关节角速度，rad/s。
        uint32_t sequence;
        uint32_t epoch;
        uint32_t received_us;      // MCU 分发时间，不是电机内部采样时钟。
        bool valid;               // 反馈与位置参考可用。
    };

    struct Config
    {
        uint32_t max_age_us = 100000;
        float filter_tau_s = 0.04f;
        float min_amplitude_rad = 0.08f;
        float min_frequency_hz = 0.25f;
        float max_frequency_hz = 2.5f;
        float stationary_velocity_rad_s = 0.02f;
        float stationary_position_rad = 0.005f;
        uint32_t stationary_hold_us = 200000;
        uint32_t memory_min_us = 550000;
        uint32_t memory_max_us = 900000;
        float resume_displacement_rad = 0.018f;
        float peak_velocity_rad_s = 0.04f;
        float max_period_change_fraction = 0.35f;
    };

    struct Output
    {
        float phase_rad = 0.0f;    // [0, 2π)，0 在正角度峰值附近，不代表脚跟着地。
        float frequency_hz = 0.0f;// 估计的步频，Hz。
        float center = 0.0f;// 位置包络中心，rad。
        float amplitude = 0.0f;// 位置包络振幅，rad。
        float filtered_position = 0.0f;// 滤波后的位置，rad。
        float filtered_velocity = 0.0f;// 滤波后的速度，rad/s。
        float confidence = 0.0f;   // 启发式质量指标，不是概率。
        State state = State::invalid;
        bool valid = false;       // 仅表示相位有效，绝不等于允许驱动执行器。
        bool memory = false;      // 暂存旧周期证据，当前相位仍需重新确认。
        bool control_valid = false;
        float control_phase_rad = 0.0f; // 旧 GC 从 G 的相平面角得到的相位，rad。
        uint32_t cycles = 0;      // 控制器累计确认的实时完整周期。
        uint32_t epoch = 0;
        uint32_t sequence = 0;
        uint32_t received_us = 0;
    };

    class EncoderGaitEstimator
    {
    public:
        explicit EncoderGaitEstimator(const Config& config = Config()) : _config(config) {}

        void reset()
        {
            _output = Output{};
            _received = false;
            _quiet = false;
            clear_motion();
        }

        const Output& output() const { return _output; }

        // 仅消费新样本时返回 true；重复样本仍需接受过期检查。
        bool update(const Input& sample, uint32_t now_us, bool control_allowed = true)
        {
            if (!control_allowed) {
                _control.invalidate();
                _output.control_valid = false;
                _output.control_phase_rad = 0.0f;
            }
            // 反馈失效或过期时清空估计，避免沿用旧相位。
            if (!configuration_valid() || !sample.valid || !sample.epoch ||
                !isfinite(sample.position) || !isfinite(sample.velocity) ||
                uint32_t(now_us - sample.received_us) > _config.max_age_us)
            {
                reset();
                return false;
            }

            if (_received && sample.epoch == _output.epoch)
            {
                const uint32_t sequence_delta = sample.sequence - _output.sequence;
                if (!sequence_delta)
                {
                    // 同一序号更改时间戳属于数据链路异常。
                    if (sample.received_us != _output.received_us) reset();
                    return false;
                }
                // 半空间比较允许序号正常回绕，并拒绝旧样本。
                if (sequence_delta >= 0x80000000u)
                {
                    reset();
                    return false;
                }
            }

            const uint32_t dt_us = sample.received_us - _output.received_us;
            if (_received && sample.epoch == _output.epoch &&
                (!dt_us || dt_us >= 0x80000000u))
            {
                reset();
                return false;
            }
            if (!_received || sample.epoch != _output.epoch ||
                dt_us > _config.max_age_us)
            {
                reset();
                seed(sample);
                return true;
            }

            const float dt_s = float(dt_us) * 1e-6f;
            // 一阶低通：间隔越长，新样本权重越大。
            const float alpha = dt_s / (_config.filter_tau_s + dt_s);
            const float previous_velocity = _output.filtered_velocity;
            const float previous_position = _output.filtered_position;
            const uint32_t previous_us = _output.received_us;
            _output.filtered_position += alpha * (sample.position - _output.filtered_position);
            _output.filtered_velocity += alpha * (sample.velocity - _output.filtered_velocity);
            _output.epoch = sample.epoch;
            _output.sequence = sample.sequence;
            _output.received_us = sample.received_us;

            // 静止判断使用原始反馈，避免滤波延迟误判停顿。
            const bool slow = fabsf(sample.velocity) <= _config.stationary_velocity_rad_s;
            if (slow)
            {
                if (!_quiet || fabsf(sample.position - _quiet_position) > _config.stationary_position_rad)
                {
                    _quiet = true;
                    _quiet_since_us = sample.received_us;
                    _quiet_position = sample.position;
                }
                if (!_suspended && uint32_t(sample.received_us - _quiet_since_us) >= _config.stationary_hold_us)
                {
                    _suspended = true;
                    _pause_us = _quiet_since_us;
                    _pause_position = _quiet_position;
                    _pause_direction = _last_direction;
                    bool upper_endpoint = false;
                    if (_output.amplitude >= _config.min_amplitude_rad) {
                        const float centered = _pause_position - _output.center;
                        if (fabsf(centered) >= 0.80f * _output.amplitude) {
                            _pause_direction = centered > 0 ? -1 : 1;
                            upper_endpoint = centered > 0;
                        }
                    } else if (_rising_armed &&
                               _cycle_max - _cycle_min >= 2.0f * _config.min_amplitude_rad &&
                               _pause_position >= _cycle_max - _config.resume_displacement_rad) {
                        _pause_direction = -1;
                        upper_endpoint = true;
                    }
                    _plateau_peak = _rising_armed && upper_endpoint;
                }
            }
            else _quiet = false;

            // 峰值之间的位置包络用于估计中心和振幅。
            _cycle_min = fminf(_cycle_min, _output.filtered_position);
            _cycle_max = fmaxf(_cycle_max, _output.filtered_position);
            bool confirmed_peak = false, live_peak = false;//是否确认峰值，是否实时峰值
            if (_suspended) {
                if (uint32_t(sample.received_us - _pause_us) >= memory_limit_us() &&
                    (_have_peak || _rising_armed || _await_peak)) {
                    discard_cycle();
                    _plateau_peak = false;
                    _pause_direction = 0;
                }
                const float displacement = sample.position - _pause_position;
                const bool moving = fabsf(displacement) >= _config.resume_displacement_rad &&
                    fabsf(sample.velocity) >= _config.peak_velocity_rad_s &&
                    displacement * sample.velocity > 0.0f;
                if (!moving) {
                    _output.state = slow ? State::stationary : State::acquiring;
                    _output.memory = _have_peak || _plateau_peak;
                    if (!_output.memory) _output.center = _output.filtered_position;
                    publish_phase(dt_s, false, false, false, false);
                    return true;
                }
                const int direction = displacement > 0.0f ? 1 : -1;
                if (_pause_direction && direction != _pause_direction) discard_cycle();
                else if (_plateau_peak && direction < 0 &&
                         (!_have_peak || (_pause_us != _last_peak_us &&
                          uint32_t(_pause_us - _last_peak_us) < 0x80000000u))) {
                    // 离开平台且方向正确后才确认峰值，避免停在峰顶时重复计数。
                    confirmed_peak = observe_peak(_pause_us, _pause_position);
                    _rising_armed = false;
                }
                _await_peak = _period_count >= 2 && !confirmed_peak;
                _suspended = _plateau_peak = false;
            }
            if (fabsf(sample.velocity) >= _config.peak_velocity_rad_s)
                _last_direction = sample.velocity > 0.0f ? 1 : -1;
            if (_output.filtered_velocity >= _config.peak_velocity_rad_s) _rising_armed = true;
            if (_rising_armed && previous_velocity > 0.0f && _output.filtered_velocity <= 0.0f)
            {
                // 速度由正转负时，线性插值求正角度峰值的时刻和位置。
                const float fraction = previous_velocity / (previous_velocity - _output.filtered_velocity);
                const uint32_t peak_us = previous_us + uint32_t(fraction * float(dt_us));
                const float peak_position = previous_position +
                    fraction * (_output.filtered_position - previous_position);
                confirmed_peak = observe_peak(peak_us, peak_position);
                live_peak = confirmed_peak;
                _await_peak = false;
                _rising_armed = false;
            }

            if (_period_count && uint32_t(sample.received_us - _last_peak_us) >
                uint32_t(1.6f * 1e6f / _output.frequency_hz))
            {
                // 长时间没有新峰值则丢弃周期证据。
                discard_cycle();
            }
            const bool valid = _period_count >= 2 && !_await_peak;
            _output.memory = _await_peak;
            _output.state = valid ? State::periodic : State::acquiring;
            publish_phase(dt_s, valid, confirmed_peak, live_peak, control_allowed);
            return true;
        }

    private:
        void publish_phase(float dt_s, bool valid, bool confirmed_peak, bool live_peak, bool control_allowed)
        {
            _output.valid = valid;
            if (_output.frequency_hz > 0.0f && _output.amplitude >= _config.min_amplitude_rad)
            {
                // q-center≈A·cosθ，qdot≈-A·2πf·sinθ；atan2 求运动学相位。
                const float x = _output.filtered_position - _output.center;
                const float y = -_output.filtered_velocity / (two_pi * _output.frequency_hz);
                _output.phase_rad = atan2f(y, x);
                if (_output.phase_rad < 0.0f) _output.phase_rad += two_pi;
            }
            if (_output.valid)
            {
                // 质量指标综合振幅、周期稳定性和已观察到的周期数。
                const float amplitude_quality = fminf(1.0f,
                    _output.amplitude / (2.0f * _config.min_amplitude_rad));
                _output.confidence = amplitude_quality * _period_quality *
                    fminf(1.0f, 0.7f + 0.1f * float(_period_count - 2));
            }
            else _output.confidence = 0.0f;
            _control.update(_output.phase_rad, _output.frequency_hz, dt_s, valid && control_allowed,
                            confirmed_peak, live_peak);
            _output.control_valid = _control.valid();
            _output.control_phase_rad = _control.phase();
            _output.cycles = _control.cycles();
        }
        // 短暂停顿保留旧周期证据的时长，受上下限约束。
        uint32_t memory_limit_us() const
        {
            if (_last_period_s <= 0.0f) return _config.memory_max_us;
            return uint32_t(fminf(float(_config.memory_max_us),
                fmaxf(float(_config.memory_min_us), 450000.0f * _last_period_s)));
        }

        bool configuration_valid() const
        {
            // uint32 回绕时间差要求各时间上限小于半个计数空间。
            return _config.max_age_us && _config.max_age_us < 0x80000000u &&
                isfinite(_config.filter_tau_s) && _config.filter_tau_s >= 0.0f &&
                isfinite(_config.min_amplitude_rad) && _config.min_amplitude_rad > 0.0f &&
                isfinite(_config.min_frequency_hz) && _config.min_frequency_hz > 0.0f &&
                isfinite(_config.max_frequency_hz) && _config.max_frequency_hz > _config.min_frequency_hz &&
                isfinite(_config.stationary_velocity_rad_s) && _config.stationary_velocity_rad_s > 0.0f &&
                isfinite(_config.stationary_position_rad) && _config.stationary_position_rad > 0.0f &&
                _config.stationary_hold_us && _config.stationary_hold_us < 0x80000000u &&
                _config.memory_min_us > _config.stationary_hold_us &&
                _config.memory_max_us >= _config.memory_min_us && _config.memory_max_us < 0x80000000u &&
                isfinite(_config.resume_displacement_rad) &&
                _config.resume_displacement_rad > _config.stationary_position_rad &&
                isfinite(_config.peak_velocity_rad_s) && _config.peak_velocity_rad_s > 0.0f &&
                isfinite(_config.max_period_change_fraction) && _config.max_period_change_fraction > 0.0f &&
                _config.max_period_change_fraction < 1.0f;
        }

        void clear_motion()
        {
            _suspended = _plateau_peak = false;
            _last_direction = _pause_direction = 0;
            discard_cycle();
        }

        void discard_cycle()
        {
            // 清除周期运动证据，但保留当前滤波位置，避免位置输出突然跳变。
            _have_peak = false;
            _rising_armed = false;
            _period_count = 0;
            _last_peak_us = 0;
            _last_period_s = 0.0f;
            _period_quality = 0.0f;
            _cycle_min = _output.filtered_position;
            _cycle_max = _output.filtered_position;
            _output.valid = false;
            _output.phase_rad = 0.0f;
            _output.frequency_hz = 0.0f;
            _output.amplitude = 0.0f;
            _output.confidence = 0.0f;
            _await_peak = false;
            _output.memory = _output.control_valid = false;
            _output.control_phase_rad = 0.0f;
            _control.invalidate();
            _output.cycles = _control.cycles();
        }

        void seed(const Input& sample)
        {
            // 新位置段的第一帧只建立基准，不立即认定周期。
            _received = true;
            _output.epoch = sample.epoch;
            _output.sequence = sample.sequence;
            _output.received_us = sample.received_us;
            _output.filtered_position = sample.position;
            _output.filtered_velocity = sample.velocity;
            _output.center = sample.position;
            _output.state = State::acquiring;
            _cycle_min = sample.position;
            _cycle_max = sample.position;
            _quiet = fabsf(sample.velocity) <= _config.stationary_velocity_rad_s;
            _quiet_since_us = sample.received_us;
            _quiet_position = sample.position;
            _rising_armed = sample.velocity >= _config.peak_velocity_rad_s;
        }

        bool observe_peak(uint32_t peak_us, float peak_position)
        {
            // 相邻正角度峰值给出周期；峰间最大、最小值给出振幅和中心。
            const float period_s = float(uint32_t(peak_us - _last_peak_us)) * 1e-6f;
            const float amplitude = 0.5f * (_cycle_max - _cycle_min);
            const bool usable_period = _have_peak &&
                period_s >= 1.0f / _config.max_frequency_hz &&
                period_s <= 1.0f / _config.min_frequency_hz &&
                amplitude >= _config.min_amplitude_rad;
            if (usable_period)
            {
                // 周期突变时重新积累证据，避免错误接续旧运动段。
                const float change = _last_period_s > 0.0f ?
                    fabsf(period_s - _last_period_s) / _last_period_s : 0.0f;
                if (_period_count && change > _config.max_period_change_fraction)
                    _period_count = 0;
                if (_period_count < 100) ++_period_count;
                _period_quality = fmaxf(0.0f, 1.0f - change / _config.max_period_change_fraction);
                _output.frequency_hz = _period_count == 1 ?
                    1.0f / period_s : 0.5f * (_output.frequency_hz + 1.0f / period_s);
                _output.center = 0.5f * (_cycle_max + _cycle_min);
                _output.amplitude = amplitude;
                _last_period_s = period_s;
            }
            else
            {
                _period_count = 0;
                _last_period_s = 0.0f;
                _output.frequency_hz = 0.0f;
                _output.amplitude = 0.0f;
            }
            _have_peak = true;
            // 拒绝本次周期也更新锚点，避免把快速振荡误认成较慢周期。
            _last_peak_us = peak_us;
            _cycle_min = peak_position;
            _cycle_max = peak_position;
            return usable_period && _period_count >= 2;
        }

        Config _config;
        Output _output;
        bool _received = false;       // 本位置段已收到首帧，可与下一帧计算时间差。
        bool _quiet = false;          // 正在累计低速且位置变化小的时长，用于判定静止。
        bool _have_peak = false;      // 已记下一个正峰，等下一个正峰来算周期。
        bool _rising_armed = false;   // 已检测到明显上行，接下来用速度由正转负识别正峰。
        bool _suspended = false;      // 已判定静止，暂停相位跟踪，等关节重新摆动。
        bool _plateau_peak = false;   // 上行后停在顶端，等向下离开时确认这个正峰。
        bool _await_peak = false;      // 短停后已重新摆动，保留旧周期，等新正峰确认相位。

        int _last_direction = 0;      // 最近一次明显摆动的方向：+1 角度增大，−1 减小，0 未知。
        int _pause_direction = 0;     // 停后预期的起摆方向；方向不符时丢弃旧周期，0 表示不限。
        uint32_t _pause_us = 0;       // 已确认停顿的起始时刻（μs），用来判断旧周期是否过期。
        float _pause_position = 0.0f; // 停顿起点的关节角（rad），用来判断是否已摆离停点。
        ControlPhase _control;        // 本侧旧 GC，维护控制相位、有效标志和已确认圈数。

        uint32_t _quiet_since_us = 0; // 本次静止候选的起始反馈时刻（μs），位置漂移超限时重新计时。
        uint32_t _last_peak_us = 0;   // 上一个正峰的时刻（μs），两峰时间差就是周期。
        float _quiet_position = 0.0f; // 静止候选开始时的关节角（rad），用来检查位置漂移。
        float _cycle_min = 0.0f;      // 当前峰间隔内的最低滤波关节角（rad）。
        float _cycle_max = 0.0f;      // 当前峰间隔内的最高滤波关节角（rad），与最低角一起算中心和半幅。
        float _last_period_s = 0.0f;  // 最近一次合格的峰间隔（s），用来判断下一圈是否突然变速。
        float _period_quality = 0.0f; // 周期稳定度（0～1），相邻峰间隔越接近，得分越高。
        uint8_t _period_count = 0;    // 连续合格的周期数，达到 2 才能锁相；GC 的累计圈数另存。
    };
}

#endif
