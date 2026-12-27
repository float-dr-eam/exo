#ifndef ENCODER_ANGLE_PHASE_H
#define ENCODER_ANGLE_PHASE_H

#include "EncoderGaitEstimator.h"

namespace encoder_gait
{
    // 每髋每轮只处理一次反馈。两种 GC 共用滤波角和静止时间，各自识别峰谷、锁相和计数。
    struct AngleObservation
    {
        enum class Frame { invalid, first, repeated, next };
        Frame frame = Frame::invalid;
        uint32_t t_us = 0;        // 本帧 CAN 反馈分发时刻，不用主循环或串口打印时刻计时。
        float dt_s = 0.0f;
        float q = 0.0f;           // 原始关节角，rad，找峰谷。
        float qf = 0.0f;          // 低通后的关节角，rad，逐拍纠偏。
        int velocity_sign = 0;    // 速度只辅助判断是否换向。
        uint32_t quiet_us = 0;

        static constexpr float filter_s = 0.030f;
        static constexpr uint32_t stop_us = 200000u;
        bool moving() const { return _moved && quiet_us < stop_us; }

        // 第 1 步，准备本侧角度。ExoData::hip_feedback 已把 Pr 和 V 换算到关节侧。
        void update(const Input& input, uint32_t now_us, bool allowed)
        {
            // 即使本轮没有新反馈，暂停或反馈过期也立即清掉旧位置段的运动证据。
            if (!allowed || !input.valid || !input.epoch || !isfinite(input.position) ||
                !isfinite(input.velocity) || now_us - input.received_us > max_gap_us)
            {
                *this = AngleObservation{};
                return;
            }

            const uint32_t dt_us = input.received_us - t_us;
            const uint32_t frames = input.sequence - _sequence;
            const bool same_epoch = input.epoch == _epoch;
            if (same_epoch && !frames && !dt_us)//如果
            {
                frame = Frame::repeated;
                return;
            }
            // 无符号差允许序号和微秒计数正常回绕。同序号改时间、倒序或零间隔都拒绝。
            if (same_epoch && (!frames || frames >= 0x80000000u || !dt_us || dt_us >= 0x80000000u))
            {
                *this = AngleObservation{};
                return;
            }

            _sequence = input.sequence;
            _epoch = input.epoch;
            t_us = input.received_us;
            q = input.position;
            velocity_sign = int(input.velocity > 0.0f) - int(input.velocity < 0.0f);
            if (!same_epoch || dt_us > max_gap_us)
            {
                frame = Frame::first;
                dt_s = 0.0f;
                qf = _still_q = q;
                _still_us = t_us;
                quiet_us = 0;
                _moved = false;
                return;
            }

            frame = Frame::next;
            dt_s = 1e-6f * dt_us;
            // α = Δt/(0.030 + Δt)，qf(k) = qf(k−1) + α·[q(k) − qf(k−1)]。
            // Δt 取两帧真实时间差（秒）。找峰仍用 q，避免把低通产生的延迟计入峰值时刻。
            qf += dt_s / (filter_s + dt_s) * (q - qf);
            // 从静止起点累计位移。若只比较相邻两帧，500 Hz 下缓慢摆动也容易被判停。
            if (fabsf(q - _still_q) > 0.005f)
            {
                _moved = true;
                _still_q = q;
                _still_us = t_us;
            }
            quiet_us = t_us - _still_us;
        }

    private:
        static constexpr uint32_t max_gap_us = 100000u;
        uint32_t _sequence = 0, _epoch = 0;
        uint32_t _still_us = 0;
        float _still_q = 0.0f;
        bool _moved = false;
    };

    // GC 的一圈从本侧髋角正峰到下一正峰。相位只供观察，不给电机发命令。
    class AnglePhase
    {
    public:
        enum class Model { asymmetric_valley, symmetric };//非对称、对称
        enum class Loss : uint8_t { none, stopped, single_stop, retreat, overrun, bad_peak, bad_travel, late_peak };

        struct Result
        {
            bool valid = false;
            bool memory = false;          // 暂时失效，仍有合格的历史周期可用。
            bool event = false;           // 仅确认新一圈的这一拍为真。
            uint32_t cycles = 0;
            float phase_rad = 0.0f;       // [0, 2π)，仅 valid 时有意义。
            float period_s = 0.0f;        // T̂，由完整峰间隔更新。
            float used_period_s = 0.0f;   // T_use，本拍实际使用的周期。
            float fall_fraction = 0.5f;   // r，正峰到谷底所占的时间比例。
            Loss loss = Loss::none;       // 最近一次失锁原因，重新锁定后清零。
        };

        explicit AnglePhase(Model model = Model::asymmetric_valley) : _model(model) {}

        // 从这里审阅一拍 GC。先判停、找峰谷，再按新节奏预测，最后用角度纠偏。
        // 公式对应 12 月 17 日研究报告第 2 节。时间用秒，角度和相位用弧度。
        Result update(const AngleObservation& hip, bool peer_moving)
        {
            _out.event = false;
            if (hip.frame == AngleObservation::Frame::invalid || hip.frame == AngleObservation::Frame::first)
            {
                *this = AnglePhase(_model);
                begin_half_cycle(hip, 0);
                return _out;
            }
            if (hip.frame == AngleObservation::Frame::repeated) return _out;

            // 第 2 步，对侧只能延长本侧短停的观察时间，不能代替本侧确认峰谷。
            if (stopped(hip, peer_moving)) return _out;
            // 第 3 步，下降转上升用谷底暂调本圈周期，上升转下降用完整周期更新历史。
            const bool anchored = observe_turn(hip);
            // 等峰超时仍按历史周期 T̂ 判断，避免一次停顿把允许等待时间越拉越长。
            if (_have_peak && _out.period_s > 0.0f &&
                (hip.t_us - _peak_us) * 1e-6f > 1.35f * _out.period_s)
            {
                clear_motion(hip, Loss::late_peak);
            }

            // 第 4 步，正峰确认时已处理本拍进度，不能再预测一次。待锁定时也不发布相位。
            if (_out.valid && !anchored) advance_phase(hip);
            if (_out.valid)
            {
                _out.phase_rad = fmodf(_travel, two_pi);
                if (_out.phase_rad < 0.0f) _out.phase_rad += two_pi;
            }
            return _out;
        }

    private:
        static float clip(float x, float lo, float hi) { return fminf(hi, fmaxf(lo, x)); }

        bool stopped(const AngleObservation& hip, bool peer_moving)
        {
            // 双侧都停时等 200 ms。已锁相且对侧还动时，允许本侧停留 clip(0.30·T̂, 0.20, 0.45) 秒。
            const uint32_t hold_us = _out.valid && peer_moving ?
                uint32_t(1e6f * clip(0.30f * _out.period_s, 0.20f, 0.45f)) : AngleObservation::stop_us;
            if (hip.quiet_us < hold_us) return false;

            // 短停后等下一正峰重新锁相，不补圈。持续静止 800 ms 后连周期也要重新测。
            const Loss cause = hold_us == AngleObservation::stop_us ? Loss::stopped : Loss::single_stop;
            if (hip.quiet_us >= 800000u) clear_motion(hip, cause);
            else lose_lock(cause);
            return true;
        }

        // 极值属于正在走的这一段。新谷底不必比上一次更低，离开本次最低点才算回升。
        bool observe_turn(const AngleObservation& hip)
        {
            // 如果方向为0，说明还没有确定运动方向。
            if (!_direction)
            {
                if (fabsf(hip.q - _extreme) >= 0.04f) begin_half_cycle(hip, hip.q > _extreme ? 1 : -1);
                return false;
            }
            if (_direction * (hip.q - _extreme) > 0.0f)//如果还没有到极值
            {
                _extreme = hip.q;//更新极值
                _first_us = _last_us = hip.t_us;//更新的首尾极值时刻
            }
            else if (fabsf(hip.q - _extreme) < 0.002f) _last_us = hip.t_us;//更新极值的尾时刻

            // 下降时看 q − q_min，上升时看 q_max − q。反向位移达到 D = max(0.04, 0.18A) 才确认。
            const float distance = _direction * (_extreme - hip.q);
            const float threshold = fmaxf(0.04f, 0.18f * _amplitude);
            const bool reversing = hip.velocity_sign == -_direction;
            if (distance < (reversing ? threshold : 1.5f * threshold)) return false;// 速度符号尚未反向或为零时多等到 1.5D，速度突变本身不能触发换向。

            // 平台取首尾时刻的中点。确认换向时才使用这个时刻，不回填已发布的相位。
            const uint32_t extremum_us = _first_us + (_last_us - _first_us) / 2;
            bool anchored = false;
            if (_direction > 0) anchored = accept_peak(hip, extremum_us);//上升
            else accept_valley(extremum_us);//下降
            begin_half_cycle(hip, -_direction);//更新方向
            return anchored;
        }

        void begin_half_cycle(const AngleObservation& hip, int direction)
        {
            _direction = direction;
            _extreme = hip.q;
            _first_us = _last_us = hip.t_us;
            _highest_angle = 0.0f;
        }

        void accept_valley(uint32_t valley_us)
        {
            _have_valley = true;
            _valley = _extreme;
            _valley_us = valley_us;
            if (!_out.valid || _model == Model::symmetric) return;

            // 报告 2.8。正峰 tH 到谷底 tL 占一圈的 r，所以 Tv = (tL − tH)/r。
            // 此时已经回升到确认点 tc。用 tc 代替 tL 会把等待确认的时间也算进去。
            const float valley_period = (_valley_us - _peak_us) * 1e-6f / _out.fall_fraction;
            // |Tv − T̂| ≤ 0.35T̂ 时，Tu = (T̂ + Tv)/2。只调余下的推进速度，不改历史 T̂ 和圈数。
            if (fabsf(valley_period - _out.period_s) <= 0.35f * _out.period_s)
                _out.used_period_s = 0.5f * (_out.period_s + valley_period);
        }

        bool accept_peak(const AngleObservation& hip, uint32_t peak_us)
        {
            // 报告 2.3、2.7。此时才知道整圈时长 Tk = tH(k+1) − tH(k)。
            // 先用旧正峰算下降时长 tL − tH(k)，再把 _peak_us 改成本次正峰。
            const float cycle_s = (peak_us - _peak_us) * 1e-6f;
            const float fall_s = (_valley_us - _peak_us) * 1e-6f;
            const float amplitude = 0.5f * (_extreme - _valley);
            const bool complete = _have_peak && _have_valley && cycle_s >= 0.4f &&
                                  cycle_s <= 4.0f && amplitude >= 0.08f;
            const bool consistent = _out.period_s <= 0.0f ||
                                    fabsf(cycle_s - _out.period_s) <= 0.35f * _out.period_s;
            // 即使本圈不合格，也从刚确认的正峰重新开始测量。
            _peak_us = peak_us;
            _have_peak = true;
            _have_valley = false;
            if (!complete || !consistent)
            {
                discard_period(Loss::bad_peak);
                return false;
            }

            // rk = (tL − tH)/Tk，r ← 0.5r + 0.5rk。每侧独立学习，不把实测中位数 61.7% 写死。
            const float split = fall_s / cycle_s;
            if (_model == Model::asymmetric_valley && split > 0.30f && split < 0.70f)
                _out.fall_fraction += 0.5f * (split - _out.fall_fraction);
            // 第一圈直接用 Tk，以后 T̂ ← 0.45T̂ + 0.55Tk。新一圈先用 Tu = T̂。
            _out.period_s = _periods ? 0.45f * _out.period_s + 0.55f * cycle_s : cycle_s;
            _out.used_period_s = _out.period_s;
            // 本圈摆动中心 c = (q_max + q_min)/2，半幅 A = (q_max − q_min)/2。
            _center = 0.5f * (_extreme + _valley);
            _amplitude = amplitude;
            if (_periods < 2) ++_periods;
            if (_periods < 2) return false;

            if (!_out.valid)
            {
                // 第三峰首次锁定或失效后重锁，补上离开峰顶到确认这一段时间，不增加圈数。
                _travel = two_pi * (hip.t_us - peak_us) * 1e-6f / _out.period_s;
                _out.valid = true;
                _out.memory = false;
                _out.loss = Loss::none;
                return true;
            }

            // 预测过零不计数。确认正峰且累计推进在 [0.75, 1.30] 圈才加一。
            // 减去 2π 后保留早到或晚到的相位差，避免直接清零使曲线突然跳动。
            _travel += two_pi * hip.dt_s / _out.period_s;
            if (_travel < 0.75f * two_pi || _travel > 1.30f * two_pi)
            {
                lose_lock(Loss::bad_travel);
                return false;
            }
            _travel -= two_pi;
            ++_out.cycles;
            _out.event = true;
            return true;
        }

        void advance_phase(const AngleObservation& hip)
        {
            // 4.1 时间预测。ω = 2π/Tu 是相位推进速度，与电机反馈的髋关节角速度不同。
            // 本拍预计前进 s = ωΔt，预测位置 p = φ_prev + s。p 允许超过 2π。
            const float omega = two_pi / _out.used_period_s;
            const float step = omega * hip.dt_s;
            const float prediction = _travel + step;

            // 4.2 角度反算。z = (qf − c)/A，限制到 [−1, 1] 再取 β = arccos(z)。
            // 同一髋角有两个解。下降段 θ = β，上升段 θ = 2π − β。
            const float z = clip((hip.qf - _center) / _amplitude, -1.0f, 1.0f);
            const float beta = acosf(z);
            const float theta = _direction < 0 ? beta : two_pi - beta;
            if (fabsf(z) < 0.85f)
            {
                // 靠近极值时反余弦对噪声敏感，只在中段检查同方向累计回退。
                if (_highest_angle - theta > 0.35f)
                {
                    lose_lock(Loss::retreat);
                    return;
                }
                _highest_angle = fmaxf(_highest_angle, theta);
            }

            // 4.3 非对称映射。u 表示角度给出的整圈进度，谷底应在 u = r。
            // 下降 u = rβ/π。上升 u = 1 − (1−r)β/π = 2r − 1 + (1−r)θ/π。
            // 两段合并为 2πu = θ + 2(r−0.5)β。再加 0.030ω，补偿角度低通的滞后。
            const float mapped = theta + 2.0f * (_out.fall_fraction - 0.5f) * beta;
            const float compensated = mapped + omega * AngleObservation::filter_s;

            // 4.4 报告 2.5。计时误差 et = ω(t − tH) − p，都是从同一正峰开始累计，不折回。
            // 角度误差 eq = (1 − z²)·wrap(2πu + 0.030ω − p)。取最短角差，靠近峰谷时少纠偏。
            const float clock_phase = omega * (hip.t_us - _peak_us) * 1e-6f;
            const float time_error = clock_phase - prediction;
            const float angle_error = (1.0f - z * z) * remainderf(compensated - prediction, two_pi);
            // φ = p + clip(Δt·(3et + 1.5eq), −0.35s, 0.35s)。限的是本拍步长的 35%，不是 0.35 rad。
            const float correction = hip.dt_s * (3.0f * time_error + 1.5f * angle_error);
            _travel = prediction + clip(correction, -0.35f * step, 0.35f * step);
            if (_travel > 1.30f * two_pi) lose_lock(Loss::overrun);
        }

        void lose_lock(Loss cause)
        {
            if (_out.valid) _out.loss = cause;
            _out.valid = false;
            _out.memory = _periods > 0;
            _out.phase_rad = 0.0f;
        }

        void discard_period(Loss cause)
        {
            _periods = 0;
            lose_lock(cause);
            _out.period_s = _out.used_period_s = _amplitude = _travel = 0.0f;
            _out.fall_fraction = 0.5f;
        }

        void clear_motion(const AngleObservation& hip, Loss cause)
        {
            discard_period(cause);
            _have_peak = _have_valley = false;
            begin_half_cycle(hip, 0);
        }

        Model _model;
        Result _out;
        int _direction = 0;                 // +1 角度上升，−1 下降，0 还没辨明方向。
        float _extreme = 0.0f;              // 当前方向上已观察到的极值，rad。
        uint32_t _first_us = 0, _last_us = 0; // 极值平台的首、末反馈时刻。
        bool _have_peak = false, _have_valley = false;
        uint32_t _peak_us = 0, _valley_us = 0; // 已确认的正峰、谷底实际出现时刻。
        float _valley = 0.0f;
        uint8_t _periods = 0;                // 连续合格周期数，达到 2 后可锁相。
        float _center = 0.0f, _amplitude = 0.0f; // 最近一圈的中心 c、半幅 A，rad。
        float _travel = 0.0f;                // 本圈累计相位，rad，只在发布时折回 [0, 2π)。
        float _highest_angle = 0.0f;         // 本次换向后 θ 的最大值，用于检查回退。
    };
}

#endif
