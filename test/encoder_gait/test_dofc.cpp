#include "../../src/src/EncoderDofc.h"
#include <assert.h>
#include <stdio.h>
#include <limits>

using namespace encoder_dofc;
static const float pi = 3.14159265358979323846f;
static void near(float actual, float expected, float tolerance = 1e-5f)
{
    assert(fabsf(actual - expected) <= tolerance);
}
static Sample sample(float q, float v, uint32_t time, uint32_t seq, uint32_t epoch = 1)
{
    Sample s;
    s.position = q; s.velocity = v; s.received_us = time;
    s.sequence = seq; s.epoch = epoch; s.valid = true;
    return s;
}
static Output pair(Baseline& baseline, float left, float right, float velocity,
                   uint32_t time, uint32_t seq, uint32_t epoch = 1)
{
    return baseline.update(sample(left, velocity, time, seq, epoch),
                           sample(right, -velocity, time, seq, epoch), time);
}
static Config fast_config()
{
    Config c;
    c.gain = 0.5f; c.filter_tau_s = 0; c.delay_us = 100000;
    c.max_slew_nm_s = 1000;
    return c;
}

int main()
{
    Baseline baseline;
    // A split stationary pose produces no theoretical assistance.
    for (uint32_t i = 0; i < 100; ++i) {
        const auto out = pair(baseline, -0.6f, 0.6f, 0, 1000 + i * 20000, i + 1);
        assert(!out.active && !out.valid); near(out.left_torque, 0);
    }
    // Defaults retain zero gain even on a moving input after warm-up.
    for (uint32_t i = 0; i < 20; ++i) {
        const auto out = pair(baseline, -0.3f, 0.3f, 1, 2001000 + i * 20000, i + 101);
        near(out.left_torque, 0);
    }

    Config c = fast_config();
    assert(baseline.configure(c));
    Output out;
    for (uint32_t i = 0; i <= 10; ++i) {
        out = pair(baseline, 0, float(i) * 0.02f, 1, 1000 + i * 20000, i + 1);
        if (i < 5) assert(!out.warmed_up);
    }
    assert(out.valid && out.active && out.warmed_up);
    near(out.left_torque, 0.5f * sinf(0.1f));
    near(out.right_torque, -out.left_torque);
    // No new sequence means no extra filter/delay steps in the 500Hz caller.
    const auto before = out;
    out = baseline.update(sample(0, 1, 201000, 11), sample(99, -1, 201000, 11), 203000);
    near(out.left_torque, before.left_torque);
    near(out.delayed_difference, before.delayed_difference);
    // Re-stamping a cached sequence cannot keep an old delay history alive.
    out = baseline.update(sample(0, 1, 203000, 11), sample(0.2f, -1, 203000, 11), 203000);
    assert(!out.valid && !out.warmed_up); near(out.left_torque, 0);

    // Interpolated history lookup is by physical time, not an index count.
    c.delay_us = 90000;
    assert(baseline.configure(c));
    for (uint32_t i = 0; i <= 10; ++i)
        out = pair(baseline, 0, float(i) * 0.02f, 1, 1000 + i * 20000, i + 1);
    near(out.delayed_difference, 0.5f * (sinf(0.1f) + sinf(0.12f)));

    // Stop timeout removes the delayed tail and empties history for restart.
    c = fast_config(); assert(baseline.configure(c));
    for (uint32_t i = 0; i < 12; ++i)
        out = pair(baseline, -0.4f, 0.4f, 1, 1000 + i * 20000, i + 1);
    assert(out.left_torque > 0);
    for (uint32_t i = 12; i < 18; ++i)
        out = pair(baseline, -0.4f, 0.4f, 0, 1000 + i * 20000, i + 1);
    assert(!out.active && !out.warmed_up); near(out.left_torque, 0);
    out = pair(baseline, -0.4f, 0.4f, 1, 361000, 19);
    assert(out.active && !out.warmed_up); near(out.left_torque, 0);

    // A 2pi coordinate change tagged by a new epoch cancels old filters/history.
    out = pair(baseline, -0.4f + 2 * pi, 0.4f, 1, 381000, 20, 2);
    assert(!out.valid); near(out.left_torque, 0);
    for (uint32_t i = 0; i < 5; ++i) {
        out = pair(baseline, -0.4f + 2 * pi, 0.4f, 1, 401000 + i * 20000, 21 + i, 2);
        assert(!out.warmed_up);
    }
    // A stale side immediately cancels the theoretical output.
    out = baseline.update(sample(0, 1, 481000, 25, 2), sample(0, 1, 481000, 25, 2), 581001);
    assert(!out.valid); near(out.left_torque, 0);

    // Finite and valid configuration/input checks are explicit.
    c.gain = std::numeric_limits<float>::quiet_NaN();
    assert(!baseline.configure(c));
    out = pair(baseline, 0, 1, 1, 1000, 1); assert(!out.valid);
    c = fast_config(); assert(baseline.configure(c));
    auto bad = sample(0, 1, 1000, 1);
    bad.position = std::numeric_limits<float>::infinity();
    out = baseline.update(bad, sample(0, 1, 1000, 1), 1000);
    assert(!out.valid);
    c.stop_hold_us = 0;
    assert(!baseline.configure(c));

    // A paired result waits for both sides to advance. Excessive skew is invalid.
    c = fast_config(); c.delay_us = 0; assert(baseline.configure(c));
    pair(baseline, -0.2f, 0.2f, 1, 1000, 1);
    out = baseline.update(sample(-0.3f, 1, 21000, 2), sample(0.2f, -1, 1000, 1), 21000);
    assert(out.received_us == 1000);
    out = baseline.update(sample(-0.3f, 1, 21000, 2), sample(0.3f, -1, 21000, 2), 21000);
    assert(out.valid && out.left_torque > 0);
    out = baseline.update(sample(-0.3f, 1, 72000, 3), sample(0.3f, -1, 21000, 2), 72000);
    assert(!out.valid); near(out.left_torque, 0);

    // Re-reading a boundary packet cannot bypass the reacquisition frame.
    pair(baseline, -0.2f, 0.2f, 1, 100000, 4);
    out = pair(baseline, -0.2f, 0.2f, 1, 120000, 5, 2);
    assert(!out.valid);
    out = baseline.update(sample(-0.2f, 1, 120000, 5, 2), sample(0.2f, -1, 120000, 5, 2), 122000);
    assert(!out.valid); near(out.left_torque, 0);
    out = pair(baseline, -0.2f, 0.2f, 1, 140000, 6, 2);
    assert(out.valid && out.left_torque > 0);

    // Exact exponential filtering preserves a constant-input step at different rates.
    float rate_results[2] = {};
    for (unsigned rate = 0; rate < 2; ++rate) {
        c = fast_config(); c.filter_tau_s = 0.1f; c.delay_us = 0;
        assert(baseline.configure(c));
        pair(baseline, 0, 0, 1, 1000, 1);
        const uint32_t dt = rate ? 10000 : 20000;
        for (uint32_t t = dt, seq = 2; t <= 200000; t += dt, ++seq)
            out = pair(baseline, 0, 0.5f, 1, 1000 + t, seq);
        rate_results[rate] = out.delayed_difference;
        near(out.delayed_difference, sinf(0.5f * (1.0f - expf(-2.0f))), 2e-5f);
    }
    near(rate_results[0], rate_results[1]);

    // Saturation and slew use N.m and real seconds, with opposite joint torques.
    c = fast_config(); c.delay_us = 0; c.gain = 100;
    c.max_torque = 0.2f; c.max_slew_nm_s = 1;
    assert(baseline.configure(c));
    for (uint32_t i = 0; i < 30; ++i) {
        out = pair(baseline, -0.5f, 0.5f, 1, 1000 + i * 20000, i + 1);
        near(out.left_torque, fminf(float(i) * 0.02f, 0.2f));
        near(out.right_torque, -out.left_torque);
    }

    // Timestamp wrap does not change a 100ms delay.
    c = fast_config(); assert(baseline.configure(c));
    const uint32_t start = 0xffff0000u;
    for (uint32_t i = 0; i <= 10; ++i)
        out = pair(baseline, 0, float(i) * 0.02f, 1, start + i * 20000, i + 1);
    assert(out.valid); near(out.left_torque, 0.5f * sinf(0.1f));

    // Buffer exhaustion cannot silently convert a 2s delay to a shorter delay.
    c.delay_us = 2000000; assert(baseline.configure(c));
    for (uint32_t i = 0; i < 2000; ++i)
        out = pair(baseline, 0, 0.2f, 1, 1000 + i * 1000, i + 1);
    assert(!out.valid && !out.warmed_up); near(out.left_torque, 0);

    puts("PASS: DOFC time-based filtering/delay, warm-up, activity/stop, gaps/epochs, finite checks, rate/saturation, wrap and bounded history (theory only).");
}
