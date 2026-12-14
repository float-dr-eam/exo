#include "../../src/src/EncoderDofc.h"
#include <assert.h>
#include <stdio.h>
#include <limits>

using namespace encoder_dofc;
static const float pi = 3.14159265358979323846f;
static void near(float actual, float expected, float tolerance = 1e-5f)
{
    if (fabsf(actual - expected) > tolerance)
        fprintf(stderr, "actual %.8f expected %.8f tolerance %.8f\n", actual, expected, tolerance);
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
        out = pair(baseline, 0, float(i) * 0.02f, -1, 1000 + i * 20000, i + 1);
        if (i < 6) assert(!out.warmed_up);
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
        out = pair(baseline, 0, float(i) * 0.02f, -1, 1000 + i * 20000, i + 1);
    near(out.delayed_difference, 0.5f * (sinf(0.1f) + sinf(0.12f)));

    // Static position with nonzero speed cannot start the gate.
    c = fast_config(); assert(baseline.configure(c));
    for (uint32_t i = 0; i < 30; ++i) {
        out = pair(baseline, -0.4f, 0.4f, 1, 1000 + i * 20000, i + 1);
        assert(!out.active && !out.warmed_up);
    }

    // Quiet torque reaches zero independently of history retention.
    c = fast_config(); assert(baseline.configure(c));
    for (uint32_t i = 0; i < 12; ++i)
        out = pair(baseline, -0.4f + float(i) * 0.02f, 0.4f, 1, 1000 + i * 20000, i + 1);
    assert(out.left_torque > 0);
    for (uint32_t i = 12; i < 30; ++i)
    {
        out = pair(baseline, -0.18f, 0.4f, 0, 1000 + i * 20000, i + 1);
        if (i == 14) near(out.gate, .8f); // 普通停顿 60 ms，已经开始收力。
        if (i == 16) near(out.left_torque, 0); // 100 ms 归零。
    }
    assert(!out.active && out.warmed_up && out.retaining); near(out.left_torque, 0);
    out = pair(baseline, -0.15f, 0.4f, 1, 601000, 31);
    assert(out.active && out.warmed_up && out.valid); // No second delay warm-up.
    for (uint32_t i = 31; i < 70; ++i)
        out = pair(baseline, -0.15f, 0.4f, 0, 1000 + i * 20000, i + 1);
    assert(!out.active && !out.warmed_up && !out.retaining);
    out = pair(baseline, -0.12f, 0.4f, 1, 1401000, 71);
    assert(out.active && !out.warmed_up); near(out.left_torque, 0);

    // A 2pi coordinate change tagged by a new epoch cancels old filters/history.
    out = pair(baseline, -0.4f + 2 * pi, 0.4f, 1, 1421000, 72, 2);
    assert(!out.valid); near(out.left_torque, 0);
    for (uint32_t i = 0; i < 5; ++i) {
        out = pair(baseline, -0.4f + 2 * pi, 0.4f, 1, 1441000 + i * 20000, 73 + i, 2);
        assert(!out.warmed_up);
    }
    // A stale side immediately cancels the theoretical output.
    out = baseline.update(sample(0, 1, 1521000, 77, 2), sample(0, 1, 1521000, 77, 2), 1621001);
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
    pair(baseline, -0.2f, 0.2f, -1, 1000, 1);
    out = baseline.update(sample(-0.3f, -1, 21000, 2), sample(0.2f, 1, 1000, 1), 21000);
    assert(out.received_us == 1000);
    out = baseline.update(sample(-0.3f, -1, 21000, 2), sample(0.3f, 1, 21000, 2), 21000);
    assert(out.valid && out.left_torque > 0);
    out = baseline.update(sample(-0.3f, 1, 72000, 3), sample(0.3f, -1, 21000, 2), 72000);
    assert(!out.valid); near(out.left_torque, 0);

    // Re-reading a boundary packet cannot bypass the reacquisition frame.
    pair(baseline, -0.2f, 0.2f, 1, 100000, 4);
    out = pair(baseline, -0.2f, 0.2f, 1, 120000, 5, 2);
    assert(!out.valid);
    out = baseline.update(sample(-0.2f, 1, 120000, 5, 2), sample(0.2f, -1, 120000, 5, 2), 122000);
    assert(!out.valid); near(out.left_torque, 0);
    out = pair(baseline, -0.22f, 0.22f, -1, 140000, 6, 2);
    assert(out.valid && out.left_torque > 0);

    // Exact exponential filtering preserves a constant-input step at different rates.
    float rate_results[2] = {};
    for (unsigned rate = 0; rate < 2; ++rate) {
        c = fast_config(); c.filter_tau_s = 0.1f; c.delay_us = 0;
        c.activity_displacement = 0.00001f;
        assert(baseline.configure(c));
        pair(baseline, 0, 0, -1, 1000, 1);
        const uint32_t dt = rate ? 10000 : 20000;
        for (uint32_t t = dt, seq = 2; t <= 200000; t += dt, ++seq)
            out = pair(baseline, 0, 0.5f + float(t) * 1e-9f, -1, 1000 + t, seq);
        rate_results[rate] = out.delayed_difference;
        near(out.delayed_difference, sinf(0.5f * (1.0f - expf(-2.0f))), 2e-4f);
    }
    near(rate_results[0], rate_results[1], 1e-5f);

    // Saturation and slew use N.m and real seconds, with opposite joint torques.
    c = fast_config(); c.delay_us = 0; c.gain = 100;
    c.max_torque = 0.2f; c.max_slew_nm_s = 1;
    assert(baseline.configure(c));
    for (uint32_t i = 0; i < 30; ++i) {
        out = pair(baseline, -0.5f, 0.5f + float(i) * 0.02f, -1, 1000 + i * 20000, i + 1);
        near(out.left_torque, fminf(float(i) * 0.02f, 0.2f));
        near(out.right_torque, -out.left_torque);
    }

    // Timestamp wrap does not change a 100ms delay.
    c = fast_config(); assert(baseline.configure(c));
    const uint32_t start = 0xffff0000u;
    for (uint32_t i = 0; i <= 10; ++i)
        out = pair(baseline, 0, float(i) * 0.02f, -1, start + i * 20000, i + 1);
    assert(out.valid); near(out.left_torque, 0.5f * sinf(0.1f));

    // Full 500 ms delay at 500 Hz, across a full buffer and timestamp wrap.
    c.delay_us = max_delay_us; assert(baseline.configure(c));
    for (uint32_t i = 0; i < 1000; ++i) {
        out = pair(baseline, 0, float(i) * 0.002f, -1, start + i * 2000, i + 1);
        if (i == 250) assert(!out.warmed_up);
        if (i >= 265) {
            assert(out.valid);
            near(out.delayed_difference, sinf(float(i - 250) * 0.002f), 1e-5f);
        }
    }
    c.delay_us = max_delay_us + 1; assert(!baseline.configure(c));

    // Turn evidence can extend the fade, but no new delayed torque pulse
    // is allowed once fading, and the stop deadline holds with fresh data.
    c = fast_config(); assert(baseline.configure(c));
    const uint32_t turn_stop = 700000;
    for (uint32_t t = 0; t < turn_stop; t += 2000) {
        const float q = t < 350000 ? 0.4f - float(t)*2e-6f :
            -0.3f + float(t-350000)*2e-6f;
        out = pair(baseline, q, -q, t < 350000 ? -2 : 2, t+1000, t/2000+1);
    }
    // 最后一帧再前进超过位移门槛，从这次确认运动的时刻精确计算静止时长。
    const float endpoint = .41f;
    out = pair(baseline, endpoint, -endpoint, 2, turn_stop + 1000, turn_stop / 2000 + 1);
    float prior_fade_torque = 1.0f;
    float held_torque = 0;
    bool extended = false;
    for (uint32_t t = turn_stop + 2000; t <= turn_stop + c.turn_hold_us; t += 2000) {
        out = pair(baseline, endpoint, -endpoint, 0, t+1000, t/2000+1);
        // 有换向证据时，已有命令保持到 110 ms，随后在 90 ms 内收至零。
        if (t == turn_stop + 60000) {
            held_torque = out.left_torque;
            assert(held_torque < -.05f);
        }
        if (t >= turn_stop + 60000 && t <= turn_stop + 110000) {
            near(out.gate, 1);
            near(out.left_torque, held_torque);
            near(out.right_torque, -held_torque);
        }
        if (t == turn_stop + 120000) {
            near(out.gate, 80.0f / 90.0f);
            near(out.left_torque, held_torque * out.gate);
        }
        if (t == turn_stop + 106000) {
            Baseline bad_feedback = baseline;
            auto left = sample(endpoint, 0, t+3000, t/2000+2);
            left.valid = false;
            const auto cancelled = bad_feedback.update(left, sample(-endpoint, 0, t+3000, t/2000+2), t+3000);
            assert(!cancelled.valid && cancelled.left_torque == 0 && cancelled.right_torque == 0);
        }
        if (out.gate < 1.0f) {
            assert(fabsf(out.left_torque) <= prior_fade_torque + 1e-6f);
            prior_fade_torque = fabsf(out.left_torque);
        }
        if (t == turn_stop + c.stop_hold_us) extended = out.active;
    }
    assert(extended && !out.active && !out.valid && out.retaining && out.warmed_up);
    near(out.left_torque, 0);

    puts("PASS: DOFC position/speed gate, finite stop fade, history retention/restart, 500 ms delay at 500 Hz, epoch/rollover, filtering and limits.");
}
