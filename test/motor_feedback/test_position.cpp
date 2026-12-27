#include "../../src/src/MotorPosition.h"
#include <assert.h>
#include <stdio.h>
#include <limits>

using namespace motor_feedback;
static void near(float a, float b) { assert(fabsf(a - b) < 0.0001f); }

static void test_v3_position_trace()
{
    V3PositionTrace right, left;
    // 右髋实测事件位置 0B54，两侧邻帧按 -69.9° 构造，时间跨越 micros() 回绕。
    const uint8_t normal[8] = {0xfd,0x45,0xff,0xff};
    const uint8_t jump[8] = {0x0b,0x54,0,0,0xff,0xf8,0x21,0};
    assert(!right.observe(normal, 0xfffffc18u, false, false, 1));
    right.last_submit_us = 900;
    assert(!right.observe(jump, 1000, true, true, 5));
    assert(!left.observe(normal, 1100, true, false, 1));
    right.last_submit_us = 2900;
    assert(right.observe(normal, 3000, true, false, 0));
    assert(right.event_epoch == 5 && right.event_submit_us == 900);
    assert(right.event.us - right.before.us == 2000 && right.after.us - right.event.us == 2000);
    assert(right.before.pos == -699 && right.event.pos == 2900 && right.after.pos == -699);
    assert(right.before.speed == -1 && right.event.speed == 0);
    assert(!right.before.enabled && right.event.enabled && right.event.overrun && !right.after.overrun);
    assert(!right.observe(normal, 5000, true, false, 0));
    assert(!left.observe(normal, 5100, true, false, 0));
}

int main()
{
    test_v3_position_trace();
    PositionReference ref;
    assert(!ref.point(0).valid);
    assert(ref.update(4.0f, 0, false, 1000));
    assert(ref.epoch == 1 && ref.reason == PositionBreak::initial);
    assert(!ref.point(1000).valid);
    assert(!ref.update(4.01f, 0.5f, false, 21000));
    const auto a = ref.point(21000);
    assert(a.valid); near(a.relative, 0.01f);
    assert(!ref.update(4.02f, 0.5f, false, 41000));
    auto b = ref.point(41000);
    float delta = 99, dt = 99;
    assert(position_difference(a, b, delta, dt));
    near(delta, 0.01f); near(dt, 0.02f);

    // Logged Start transition: never subtract pre-enable from post-enable P.
    assert(ref.update(-1.65981f, 0.5f, true, 61000));
    assert(ref.reason == PositionBreak::enabled_changed && ref.epoch == 2);
    assert(!position_difference(b, ref.point(61000), delta, dt));
    near(ref.relative, 0);
    assert(!ref.update(-1.65f, 0.5f, true, 81000));
    b = ref.point(81000); assert(b.valid);
    assert(!position_difference(a, b, delta, dt)); // Both valid, different epochs.

    // Delayed driver representation switch, after the enabled flag settled.
    assert(ref.update(-1.65f + 2 * pi, 0, true, 101000));
    assert(ref.reason == PositionBreak::discontinuity && ref.epoch == 3);
    assert(!ref.point(101000).valid); near(ref.relative, 0);
    assert(!ref.update(-1.65f + 2 * pi + 0.01f, 0.5f, true, 121000));
    near(ref.relative, 0.01f);
    assert(ref.update(12.0f, 0, true, 141000)); // Not necessarily a 2pi wrap.
    assert(ref.reason == PositionBreak::discontinuity); near(ref.relative, 0);

    // Large motion supported by V is not modulo-reduced or clipped.
    PositionReference fast;
    fast.update(0, 400, true, 1000);
    assert(!fast.update(8.0f, 400, true, 21000));
    assert(fast.epoch == 1); near(fast.relative, 8.0f);
    assert(!fast.update(16.0f, 400, true, 41000)); near(fast.relative, 16.0f);

    assert(!ref.point(241001).valid); // Silence invalidates even before a new frame.
    assert(ref.update(12.1f, 0, true, 241001));
    assert(ref.reason == PositionBreak::feedback_gap && !ref.point(241001).valid);
    assert(!ref.update(12.1f, 0, true, 261001));
    assert(ref.point(261001).valid);
    ref.invalidate(); // Zero / configuration / submitted enable command.
    assert(!ref.point(261001).valid);
    assert(ref.update(0.1f, 0, true, 281001));
    assert(ref.reason == PositionBreak::reset_requested);
    assert(ref.update(0.1f, 0, true, 281001));
    assert(ref.reason == PositionBreak::duplicate_time && !ref.point(281001).valid);

    const auto epoch = ref.epoch;
    assert(!ref.update(std::numeric_limits<float>::quiet_NaN(), 0, true, 301001));
    assert(!ref.point(301001).valid && ref.epoch == epoch);
    assert(!ref.update(0, std::numeric_limits<float>::infinity(), true, 301001));
    assert(ref.update(0.2f, 0, true, 321001));
    assert(ref.epoch == epoch + 1); near(ref.relative, 0);

    PositionReference wrap;
    wrap.update(0, 1, false, 0xffff8000u);
    assert(!wrap.update(0.02f, 1, false, 0xffffce20u));
    const auto w1 = wrap.point(0xffffce20u);
    assert(!wrap.update(0.04f, 1, false, 0x1c40u));
    assert(position_difference(w1, wrap.point(0x1c40u), delta, dt));
    near(delta, 0.02f); near(dt, 0.02f);
    assert(!position_difference(w1, w1, delta, dt));
    assert(!position_difference(wrap.point(0x1c40u), w1, delta, dt));

    PositionReference left, right;
    left.update(-4.83456f, 0, false, 1000);
    right.update(4.62338f, 0, false, 1000);
    left.update(-4.83456f + 0.01f, 0.5f, false, 21000);
    right.update(4.62338f - 0.01f, -0.5f, false, 21000);
    near(left.relative, 0.01f); near(right.relative, -0.01f);
    left.update(1.56731f, 0, true, 41000);
    assert(left.epoch == 2 && right.epoch == 1);
    puts("PASS: position segments, enable/zero/gaps, delayed jumps, preserved multi-turn motion, invalid data, time wrap and independent motors.");
}
