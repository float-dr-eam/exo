#ifndef ENCODER_GAIT_ESTIMATOR_H
#define ENCODER_GAIT_ESTIMATOR_H

#include <stdint.h>
#include <math.h>

// 因果运动学相位基线估计器：只使用当前及过去的编码器数据，不看未来样本。
// 本模块不负责判断“是否正在走路”，也不拥有执行器；每个关节、每个位置段
// 都应使用独立实例。
namespace encoder_gait
{
    constexpr float pi = 3.14159265358979323846f;
    constexpr float two_pi = 2.0f * pi;

    enum class State : uint8_t { invalid = 0, stationary = 1, acquiring = 2, periodic = 3 };

    struct Input
    {
        float position;           // 关节角 q，单位 rad；原点由当前位置段自行定义。
        float velocity;           // 关节角速度 qdot，单位 rad/s；方向约定与 position 相同。
        uint32_t sequence;
        uint32_t epoch;
        uint32_t received_us;      // MCU 分发时间，不是电机内部采样时钟。
        bool valid;               // 反馈新鲜、数值有限且位置参考可用。
    };

    struct Config
    {
        uint32_t max_age_us = 100000;          // 允许的最大反馈年龄。
        float filter_tau_s = 0.04f;             // 一阶低通时间常数 tau。
        float min_amplitude_rad = 0.08f;        // 认可周期运动所需的最小振幅。
        float min_frequency_hz = 0.25f;         // 周期检测的最低频率。
        float max_frequency_hz = 2.5f;          // 周期检测的最高频率。
        float stationary_velocity_rad_s = 0.02f;// 静止速度阈值。
        float stationary_position_rad = 0.005f; // 静止期间允许的位置漂移。
        uint32_t stationary_hold_us = 250000;   // 持续静止多久才进入 stationary。
        float peak_velocity_rad_s = 0.04f;      // 允许寻找峰值前的最小正速度。
        float max_period_change_fraction = 0.35f;// 相邻周期最大相对变化率。
    };

    struct Output
    {
        float phase_rad = 0.0f;    // [0, 2pi)，0 在正角度峰值附近，不代表脚跟着地。
        float frequency_hz = 0.0f;
        float center = 0.0f;
        float amplitude = 0.0f;
        float filtered_position = 0.0f;
        float filtered_velocity = 0.0f;
        float confidence = 0.0f;   // 启发式质量指标，不是概率。
        State state = State::invalid;
        bool valid = false;       // 仅表示相位有效，绝不等于允许驱动执行器。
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

        // 只有真正消费了新的可用样本才返回 true。相同 sequence 的重复样本不会
        // 再次滤波、推进相位或计数周期；但每次调用仍会检查反馈是否过期。
        bool update(const Input& sample, uint32_t now_us)
        {
            // epoch 为 0、反馈无效、数值非有限或反馈过期时，整个估计状态清零。
            // 这样可以避免把断裂位置段、NaN 或旧数据继续解释成步态。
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
                    // 重复缓存样本必须保持原时间戳；若调用方改了时间戳，
                    // 说明数据链路异常，不能用重新盖章来掩盖反馈中断。
                    if (sample.received_us != _output.received_us) reset();
                    return false;
                }
                // uint32 sequence 正常回绕仍被视为向前；若差值落在半个整数空间
                // 之后，则更像是倒放/重放的旧样本，必须丢弃。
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
            // 自适应一阶低通：
            //   alpha = dt / (tau + dt)
            //   x_filtered(k) = x_filtered(k-1) + alpha * (x(k)-x_filtered(k-1))
            // dt 越大，越信任新样本；tau 越大，滤波越平滑但延迟越明显。
            const float alpha = dt_s / (_config.filter_tau_s + dt_s);
            const float previous_velocity = _output.filtered_velocity;
            const float previous_position = _output.filtered_position;
            const uint32_t previous_us = _output.received_us;
            _output.filtered_position += alpha * (sample.position - _output.filtered_position);
            _output.filtered_velocity += alpha * (sample.velocity - _output.filtered_velocity);
            _output.epoch = sample.epoch;
            _output.sequence = sample.sequence;
            _output.received_us = sample.received_us;

            // 只有原始速度和滤波后速度都很小，才开始累计“静止保持时间”。
            // 期间位置漂移过大则重新起算，避免把慢速运动误判为静止。
            if (fabsf(sample.velocity) <= _config.stationary_velocity_rad_s &&
                fabsf(_output.filtered_velocity) <= _config.stationary_velocity_rad_s)
            {
                if (!_quiet || fabsf(sample.position - _quiet_position) > _config.stationary_position_rad)
                {
                    _quiet = true;
                    _quiet_since_us = sample.received_us;
                    _quiet_position = sample.position;
                }
                if (uint32_t(sample.received_us - _quiet_since_us) >= _config.stationary_hold_us)
                {
                    clear_motion();
                    _output.center = _output.filtered_position;
                    _output.state = State::stationary;
                    return true;
                }
            }
            else _quiet = false;

            // 在两个正向峰值之间记录位置包络，后续用 max/min 估计中心和振幅。
            _cycle_min = fminf(_cycle_min, _output.filtered_position);
            _cycle_max = fmaxf(_cycle_max, _output.filtered_position);
            if (_output.filtered_velocity >= _config.peak_velocity_rad_s) _rising_armed = true;
            if (_rising_armed && previous_velocity > 0.0f && _output.filtered_velocity <= 0.0f)
            {
                // 速度从正变负，说明通过正角度峰值。峰值通常发生在两个采样点
                // 之间，因此按速度过零在线性插值，估计更准确的峰值时刻和位置。
                // fraction = v_prev / (v_prev - v_now)
                const float fraction = previous_velocity / (previous_velocity - _output.filtered_velocity);
                const uint32_t peak_us = previous_us + uint32_t(fraction * float(dt_us));
                const float peak_position = previous_position +
                    fraction * (_output.filtered_position - previous_position);
                observe_peak(peak_us, peak_position);
                _rising_armed = false;
            }

            if (_period_count && uint32_t(sample.received_us - _last_peak_us) >
                uint32_t(1.6f * 1e6f / _output.frequency_hz))
            {
                // 超过约 1.6 个预计周期仍没有新峰值，认为运动已中断或频率失配。
                clear_motion();
            }
            _output.valid = _period_count >= 2;
            _output.state = _output.valid ? State::periodic : State::acquiring;
            if (_output.frequency_hz > 0.0f && _output.amplitude >= _config.min_amplitude_rad)
            {
                // 用同一个因果滤波器处理 q 和 qdot，因此相位保留真实滤波延迟。
                // 不使用未来样本，也不强制相位单调递增，以免掩盖反向运动或变速。
                //
                // 对近似正弦运动：
                //   q - center = A * cos(theta)
                //   qdot       = -A * omega * sin(theta)
                //   omega      = 2*pi*f
                // 因此构造单位圆坐标：
                //   x = q_filtered - center
                //   y = -qdot_filtered / (2*pi*f)
                // 再由 atan2(y, x) 求 theta。
                const float x = _output.filtered_position - _output.center;
                const float y = -_output.filtered_velocity / (two_pi * _output.frequency_hz);
                _output.phase_rad = atan2f(y, x);
                if (_output.phase_rad < 0.0f) _output.phase_rad += two_pi;
            }
            if (_output.valid)
            {
                // 置信度由三项共同决定：
                // 1) 振幅是否明显高于最小门槛；
                // 2) 当前周期与上一周期是否稳定；
                // 3) 是否已经积累足够多的周期（最多只继续缓慢增加）。
                const float amplitude_quality = fminf(1.0f,
                    _output.amplitude / (2.0f * _config.min_amplitude_rad));
                _output.confidence = amplitude_quality * _period_quality *
                    fminf(1.0f, 0.7f + 0.1f * float(_period_count - 2));
            }
            else _output.confidence = 0.0f;
            return true;
        }

    private:
        bool configuration_valid() const
        {
            // 时间差采用 uint32 回绕算法，因此相关上限必须小于 2^31 us；
            // 各阈值还必须是有限、正数，并满足最小频率 < 最大频率。
            return _config.max_age_us && _config.max_age_us < 0x80000000u &&
                isfinite(_config.filter_tau_s) && _config.filter_tau_s >= 0.0f &&
                isfinite(_config.min_amplitude_rad) && _config.min_amplitude_rad > 0.0f &&
                isfinite(_config.min_frequency_hz) && _config.min_frequency_hz > 0.0f &&
                isfinite(_config.max_frequency_hz) && _config.max_frequency_hz > _config.min_frequency_hz &&
                isfinite(_config.stationary_velocity_rad_s) && _config.stationary_velocity_rad_s > 0.0f &&
                isfinite(_config.stationary_position_rad) && _config.stationary_position_rad > 0.0f &&
                _config.stationary_hold_us && _config.stationary_hold_us < 0x80000000u &&
                isfinite(_config.peak_velocity_rad_s) && _config.peak_velocity_rad_s > 0.0f &&
                isfinite(_config.max_period_change_fraction) && _config.max_period_change_fraction > 0.0f &&
                _config.max_period_change_fraction < 1.0f;
        }

        void clear_motion()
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
        }

        void seed(const Input& sample)
        {
            // 新位置段、首次输入或反馈间断后的第一帧只负责建立初始状态，
            // 不立即声称已经检测到周期。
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

        void observe_peak(uint32_t peak_us, float peak_position)
        {
            // 相邻正峰值的时间差就是周期：
            //   T = t_peak(k) - t_peak(k-1)
            //   f = 1 / T
            // 一个周期的角度振幅用该周期内包络估计：
            //   center = (max + min) / 2
            //   amplitude = (max - min) / 2
            const float period_s = float(uint32_t(peak_us - _last_peak_us)) * 1e-6f;
            const float amplitude = 0.5f * (_cycle_max - _cycle_min);
            const bool usable_period = _have_peak &&
                period_s >= 1.0f / _config.max_frequency_hz &&
                period_s <= 1.0f / _config.min_frequency_hz &&
                amplitude >= _config.min_amplitude_rad;
            if (usable_period)
            {
                // 周期变化过大时，清空既有周期计数，防止把突变运动接续成
                // 一个看似稳定的步态；频率则采用相邻估计的简单平均。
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
                // 周期过快、过慢或振幅太小，不能作为有效步态周期。
                _period_count = 0;
                _last_period_s = 0.0f;
                _output.frequency_hz = 0.0f;
                _output.amplitude = 0.0f;
            }
            _have_peak = true;
            // 即使本次周期被拒绝，也要移动峰值锚点；否则快速振荡可能被
            // 错误地按较慢的子谐波接受。
            _last_peak_us = peak_us;
            _cycle_min = peak_position;
            _cycle_max = peak_position;
        }

        Config _config;
        Output _output;
        bool _received = false, _quiet = false, _have_peak = false, _rising_armed = false;
        uint32_t _quiet_since_us = 0, _last_peak_us = 0;
        float _quiet_position = 0.0f, _cycle_min = 0.0f, _cycle_max = 0.0f;
        float _last_period_s = 0.0f, _period_quality = 0.0f;
        uint8_t _period_count = 0;
    };
}

#endif
