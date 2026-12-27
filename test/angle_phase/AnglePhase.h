#pragma once
// 仅用于离线研究，复用生产代码的输入结构。每侧独立保存状态，不生成电机命令。
#include "EncoderGaitEstimator.h"

// 对侧仅提供“最近 200 ms 动过”这个信息。换段或反馈中断后重新观察位移。
class PeerMotion {
public:
    bool update(uint32_t now, uint32_t epoch, uint32_t t, bool valid, float q) {
        if (!valid || !epoch || now-t > 100000u || !isfinite(q)) {
            last_epoch = 0;
            return false;
        }
        if (last_epoch != epoch || t-last_t > 100000u || fabsf(q-still_q) > .005f) {
            moved = last_epoch == epoch && t-last_t <= 100000u;
            still_q = q;
            still_t = t;
        }
        last_epoch = epoch;
        last_t = t;
        return moved && t-still_t < 200000u;
    }

private:
    uint32_t last_epoch=0, last_t=0, still_t=0;
    float still_q=0;
    bool moved=false;
};

class AnglePhase {
public:
    // 回放中只在有效转无效的那一行读取，区分停顿、退相位和迟到的峰。
    enum Reason { none, quiet, single_timeout, retreat, overrun, bad_peak, bad_travel, late_peak };
    Reason reason() const { return why; }
    struct Output {
        bool valid = false, event = false;
        float phase = 0, hz = 0;
        unsigned cycles = 0;
    };

    Output update(const encoder_gait::Input& s, uint32_t now, bool allowed,
                  bool peer_moving, bool use_sign=true,
                  float angle_gain=1.5f, bool learn_split=false) {
        event = false;
        why = none;
        if (!allowed || !s.valid || !s.epoch || !isfinite(s.position) || !isfinite(s.velocity) ||
            now-s.received_us > 100000u) return reset();
        if (!seen || s.epoch != prev.epoch) return seed(s);
        const uint32_t dt_us = s.received_us-prev.received_us;
        if (s.sequence == prev.sequence)
            return dt_us ? reset() : result();
        if (s.sequence-prev.sequence >= 0x80000000u || !dt_us || dt_us >= 0x80000000u)
            return reset();
        if (dt_us > 100000u) return seed(s);
        prev = s;
        const float dt = 1e-6f * dt_us;
        const float q = s.position;
        const uint32_t t = s.received_us;
        qf += dt/(.030f+dt)*(q-qf);

        // 只用位置判断停顿。短停撤销有效性，等新正峰重新锚定，不补算停顿期间的圈数。
        if (fabsf(q-still_q) > .005f) {
            still_q = q;
            still_t = t;
        }
        // 对侧只辅助判断是否整体停步，不能替本侧锁相或提供峰值。单腿停住也有预测时限。
        const uint32_t hold = locked && peer_moving ?
            uint32_t(1.e6f*clip(.30f*period,.20f,.45f)) : 200000u;
        if (t-still_t >= hold) {
            why = hold == 200000u ? quiet : single_timeout;
            locked = false;
            if (t-still_t >= 800000u) clear_motion(q,t);
            return result();
        }

        // 角度离开极值才确认换向。速度只看正负，为零或方向不一致时多等一段位移。
        const int sign = use_sign ? int(s.velocity>0)-int(s.velocity<0) : 0;
        bool top = false;
        if (!direction) {
            if (fabsf(q-extreme) >= .04f) turn(q,t,q>extreme ? 1 : -1);
        } else {
            if (direction*(q-extreme)>0) {
                extreme = q;
                first = last = t;
            } else if (fabsf(q-extreme)<.002f) last=t;
            const float distance = direction*(extreme-q);
            const float threshold = fmaxf(.04f, .18f*amp)*(sign == -direction ? 1.f : 1.5f);
            if (distance >= threshold) {
                if (direction > 0) {
                    // 平顶取已观察到的最高位置首尾的中点。当前才确认，绝不回填之前的相位。
                    top = accept_peak(first + (last-first)/2, extreme, t, dt);
                } else {
                    valley = extreme;
                    valley_t = first+(last-first)/2;
                    have_valley = true;
                }
                turn(q,t,-direction);
            }
        }
        if (have_peak && period>0 && (t-peak_t)*1e-6f>1.35f*period) {
            why = late_peak;
            clear_motion(q,t);
        }
        if (!locked || top) return result();

        const float omega = encoder_gait::two_pi / period;
        const float step = omega*dt;
        const float prediction = travel + step;
        const float z = clip((qf-center)/amp,-1,1);
        const float theta = acosf(z);
        const float observed = direction<0 ? theta : encoder_gait::two_pi-theta;

        // 仍检查同一方向内的真实退相位。靠近端点时 acos 对小误差敏感，交给换向判定。
        if (fabsf(z)<.85f) {
            if (high-observed > .35f) {
                why = retreat;
                locked = false;
                return result();
            }
            high = fmaxf(high,observed);
        }
        // 两个误差分别来自已确认峰值的时刻和此刻角度。限制校正量，避免单点决定整圈。
        const float clock_phase = omega*(t-peak_t)*1e-6f;
        // 按当前周期补偿位置一阶低通约 30 ms 的相位滞后。越靠近端点，角度校正权重越低。
        // 对照组允许下降段和上升段时间不同。只用上一圈已确认的峰谷估计，当前圈不提前看谷底。
        const float mapped = learn_split ? observed+2.f*(fall_fraction-.5f)*theta : observed;
        const float angle_error = (1-z*z)*wrap(mapped+omega*.030f-prediction);
        const float pull = dt*(3.f*(clock_phase-prediction)+angle_gain*angle_error);
        travel = prediction + clip(pull,-.35f*step,.35f*step);
        if (travel>1.30f*encoder_gait::two_pi) {
            why = overrun;
            locked = false;
        }
        return result();
    }

private:
    Reason why=none;
    encoder_gait::Input prev{};
    bool seen=false, locked=false, have_valley=false, have_peak=false, event=false;
    int direction=0;
    unsigned periods=0, cycles=0;
    float qf=0, extreme=0, valley=0, center=0, amp=0, period=0;
    float fall_fraction=.5f;
    uint32_t valley_t=0;
    float travel=0, high=0, still_q=0;
    uint32_t first=0, last=0, peak_t=0, still_t=0;

    static float clip(float x,float lo,float hi) { return fminf(hi,fmaxf(lo,x)); }
    static float wrap(float x) { return remainderf(x,encoder_gait::two_pi); }
    Output result() const {
        float ph = fmodf(travel,encoder_gait::two_pi);
        if (ph<0) ph+=encoder_gait::two_pi;
        return {locked,event,locked ? ph : 0,period>0 ? 1.f/period : 0,cycles};
    }
    Output reset() { *this = AnglePhase{}; return result(); }
    Output seed(const encoder_gait::Input& s) {
        reset();
        seen = true;
        prev = s;
        extreme = still_q = qf = s.position;
        still_t = s.received_us;
        return result();
    }
    void turn(float q,uint32_t t,int dir) {
        direction=dir;
        extreme=q;
        first=last=t;
        high=0;
    }
    void clear_motion(float q,uint32_t t) {
        locked=have_valley=have_peak=false;
        periods=0;
        fall_fraction=.5f;
        period=amp=travel=0;
        turn(q,t,0);
    }
    bool accept_peak(uint32_t when,float peak,uint32_t t,float dt) {
        const uint32_t from_peak = valley_t-peak_t;
        const float T = (when-peak_t)*1e-6f;
        const float A = (peak-valley)*.5f;
        const bool usable = have_peak && have_valley && T>=.4f && T<=4.f && A>=.08f;
        const bool consistent = period<=0 || fabsf(T-period)<=.35f*period;
        have_peak=true;
        peak_t=when;
        have_valley=false;
        if (!usable || !consistent) {
            why=bad_peak;
            locked=false;
            periods=0;
            fall_fraction=.5f;
            period=amp=0;
            return false;
        }
        const float split = from_peak*1.e-6f/T;
        if (split>.30f && split<.70f) fall_fraction += .5f*(split-fall_fraction);
        period=periods ? .45f*period+.55f*T : T;
        center=(peak+valley)*.5f;
        amp=A;
        if (periods<2) ++periods;
        if (periods<2) return false;
        const float tau=encoder_gait::two_pi;
        if (!locked) {
            travel=tau*(t-when)*1e-6f/period;
            locked=true;
        } else {
            // cy 只在真实的下一正峰确认时增加，相位预测跨过零点不会触发事件。
            travel+=tau*dt/period;
            if (travel<.75f*tau || travel>1.30f*tau) {
                why=bad_travel;
                locked=false;
                return false;
            }
            travel-=tau;
            ++cycles;
            event=true;
        }
        return true;
    }
};
