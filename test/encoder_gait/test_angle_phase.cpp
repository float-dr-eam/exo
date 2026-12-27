#include "../../src/src/EncoderResearch.h"
#include <cassert>
#include <cstdio>
#include <limits>

using encoder_gait::AnglePhase;
using encoder_gait::Input;
using encoder_gait::pi;

struct Walk
{
    encoder_research::Engine engine;
    encoder_research::Data data;
    Input left{0, 0, 0, 1, 0, true}, right = left;

    // 500 Hz，下降时间占 61.7%。两髋镜像，反馈速度只提供符号。
    void sample(unsigned i, unsigned period = 600, bool freeze_left = false, float speed = 1.0f)
    {
        const double u = double(i % period) / period;
        const double angle = pi * (u < .617 ? u / .617 : 1 + (u - .617) / .383);
        const float q = float(.1 + .3 * cos(angle));
        const float v = u == 0 ? 0.0f : (u < .617 ? -speed : speed);
        if (!freeze_left) left.position = q;
        left.velocity = freeze_left ? 0.0f : v;
        right.position = .2f - q;
        right.velocity = -v;
        ++left.sequence;
        ++right.sequence;
        left.received_us += 2000;
        right.received_us += 2000;
        update();
    }

    void update(bool allowed = true)
    {
        engine.update_phases(left, right, true, true, allowed, left.received_us, data);
    }
};

static Walk steady_walk()
{
    Walk w, faster_velocity;
    uint32_t events = 0;
    for (unsigned i = 0; i <= 3900; ++i)
    {
        w.sample(i);
        faster_velocity.sample(i, 600, false, 20.0f);
        const auto& gc = w.data.left_gc;
        assert(gc.phase_rad == faster_velocity.data.left_gc.phase_rad);
        assert(gc.valid == faster_velocity.data.left_gc.valid);
        assert(gc.phase_rad >= 0.0f && gc.phase_rad < encoder_gait::two_pi);
        if (i <= 1800) assert(!gc.valid);
        if (gc.event)
        {
            ++events;
            w.update();   // 同一反馈重复进入主循环，不能再发一次周期事件。
            assert(!w.data.left_gc.event);
        }
        assert(gc.cycles == events);
    }
    const auto& g = w.data.left_gc;
    assert(events == 3 && g.valid && w.data.right_gc.valid);
    assert(fabsf(g.period_s - 1.2f) < .002f && g.used_period_s == g.period_s);
    assert(fabsf(g.fall_fraction - .617f) < .01f);
    assert(fabsf(w.data.right_gc.fall_fraction - .383f) < .01f);
    assert(w.data.left_symmetric.fall_fraction == .5f);
    return w;
}

static void test_stops(const Walk& steady)
{
    Walk both = steady, single = steady;
    const uint32_t before = steady.data.left_gc.cycles;
    for (unsigned i = 1; i <= 410; ++i)
    {
        both.sample(3900);
        single.sample(3900 + i, 600, true);
        if (i == 110)
        {
            assert(!both.data.left_gc.valid && both.data.left_gc.memory);
            assert(both.data.left_gc.loss == AnglePhase::Loss::stopped);
            assert(single.data.left_gc.valid && single.data.right_gc.valid);
        }
        if (i == 190)
        {
            assert(!single.data.left_gc.valid && single.data.right_gc.valid);
            assert(single.data.left_gc.loss == AnglePhase::Loss::single_stop);
        }
    }
    assert(!both.data.left_gc.memory && both.data.left_gc.period_s == 0.0f);
    assert(!single.data.left_gc.memory && single.data.right_gc.valid);
    assert(both.data.left_gc.cycles == before && single.data.left_gc.cycles == before);

    // 恢复后首峰只锚定，不把停顿期间漏掉的相位补算一圈。
    Walk resume = steady;
    for (unsigned i = 0; i < 120; ++i) resume.sample(3900);
    assert(!resume.data.left_gc.valid && resume.data.left_gc.memory);
    for (unsigned i = 3901; i < 4400; ++i) resume.sample(i);
    assert(resume.data.left_gc.valid && resume.data.left_gc.cycles == before);
}

static void test_feedback(const Walk& steady)
{
    Walk w = steady;
    w.update(false);
    assert(!w.data.left_gc.valid && !w.data.right_gc.valid && w.data.left_gc.period_s == 0);
    w.update();
    assert(!w.data.left_gc.valid && !w.data.right_gc.valid && w.data.left_gc.cycles == 0);

    for (int fault = 0; fault < 7; ++fault)
    {
        w = steady;
        switch (fault)
        {
            case 0: ++w.left.epoch; break;
            case 1: w.left.valid = false; break;
            case 2: --w.left.sequence; break;
            case 3: ++w.left.received_us; break;
            case 4: w.left.velocity = std::numeric_limits<float>::quiet_NaN(); break;
            case 5: ++w.left.sequence; w.left.received_us -= 1; break;
            case 6: w.left.position = std::numeric_limits<float>::infinity(); break;
        }
        w.engine.update_phases(w.left, w.right, true, true, true, steady.left.received_us + 1, w.data);
        assert(!w.data.left_gc.valid && !w.data.left_symmetric.valid && w.data.left_gc.period_s == 0);
        assert(w.data.right_gc.valid && w.data.right_gc.cycles == steady.data.right_gc.cycles);
    }
    w = steady;
    w.engine.update_phases(w.left, w.right, true, true, true, w.left.received_us + 100001, w.data);
    assert(!w.data.left_gc.valid && !w.data.right_gc.valid);
    w = steady;
    ++w.left.sequence;
    w.left.received_us += 100001;
    w.update();
    assert(!w.data.left_gc.valid && w.data.left_gc.period_s == 0);

    Walk rollover;
    rollover.left.received_us = rollover.right.received_us = UINT32_MAX - 7200000u;
    rollover.left.sequence = rollover.right.sequence = UINT32_MAX - 3800u;
    for (unsigned i = 0; i <= 3900; ++i) rollover.sample(i);
    assert(rollover.data.left_gc.cycles == steady.data.left_gc.cycles);
    assert(rollover.data.left_gc.phase_rad == steady.data.left_gc.phase_rad);
}

static void test_slowdown()
{
    Walk w;
    for (unsigned i = 0; i < 3600; ++i) w.sample(i);
    unsigned main_ms = 0, baseline_ms = 0, adjustment_ms = 0;
    for (unsigned i = 0; i <= 850; ++i)
    {
        const auto prev = w.data.left_gc, other = w.data.left_symmetric;
        w.sample(i, 750);
        const auto& gc = w.data.left_gc;
        const auto& symmetric = w.data.left_symmetric;
        assert(symmetric.used_period_s == symmetric.period_s);
        if (i < 150) continue;  // 上一正峰还在等待确认，期间 Tu 可能仍沿用上一圈的谷底。
        if (gc.used_period_s > gc.period_s && !adjustment_ms)
        {
            adjustment_ms = i * 2;
            assert(fabsf(gc.period_s - 1.2f) < .005f);
            assert(gc.used_period_s > 1.3f && gc.used_period_s < 1.4f);
        }
        if (gc.valid && prev.phase_rad - gc.phase_rad > pi) main_ms = i * 2;
        if (symmetric.valid && other.phase_rad - symmetric.phase_rad > pi) baseline_ms = i * 2;
        assert(!gc.event && !symmetric.event);
    }
    // 报告第 5 节的反例。预测仍提前过零，确认峰值前已经超时，不能误报完整一圈。
    assert(adjustment_ms > 920 && adjustment_ms < 1100);
    assert(baseline_ms < main_ms && main_ms < 1500);
    assert(!w.data.left_gc.valid && w.data.left_gc.loss == AnglePhase::Loss::late_peak);
    std::printf("Slowdown: valley confirmed %u ms, symmetric wrap %u ms, GC wrap %u ms\n",
                adjustment_ms, baseline_ms, main_ms);
}

int main()
{
    const Walk steady = steady_walk();
    test_stops(steady);
    test_feedback(steady);
    test_slowdown();
    std::puts("PASS: angle GC, peer hold, stops, re-lock, feedback resets, rollover and slowdown.");
}
