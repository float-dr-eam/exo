#include "../../src/src/EncoderGaitEstimator.h"
#include <assert.h>
#include <stdio.h>
#include <limits>

using encoder_gait::EncoderGaitEstimator;
using encoder_gait::Input;
using encoder_gait::State;
using encoder_gait::two_pi;

static float phase_error(float actual, float expected)
{
    float delta = actual - expected;
    while (delta > encoder_gait::pi) delta -= two_pi;
    while (delta < -encoder_gait::pi) delta += two_pi;
    return delta;
}

struct Stream
{
    EncoderGaitEstimator estimator;
    uint32_t us = 1000, seq = 0, epoch = 1;
    Input last = {0, 0, 0, 1, 1000, true};

    void sample(float q, float v, uint32_t interval_us = 20000)
    {
        us += interval_us;
        last = Input{q, v, ++seq, epoch, us, true};
        assert(estimator.update(last, us));
    }

    void sine(float time_s, float frequency = 1.0f, float amplitude = 0.4f, float center = 0.8f,
              float phase_offset = 0.0f, uint32_t interval_us = 20000)
    {
        const float phi = two_pi * frequency * time_s + phase_offset;
        sample(center + amplitude * cosf(phi), -two_pi * frequency * amplitude * sinf(phi), interval_us);
    }
};

int main()
{
    Stream stationary;
    for (int i = 0; i < 150; ++i) stationary.sample(1.5f, 0);
    assert(stationary.estimator.output().state == State::stationary);
    assert(!stationary.estimator.output().valid);
    assert(stationary.estimator.output().confidence == 0);

    Stream periodic;
    float error_sq = 0;
    unsigned error_count = 0;
    int first_lock = -1;
    for (int i = 0; i < 500; ++i)
    {
        const float t = float(i) * 0.02f;
        periodic.sine(t);
        const auto& out = periodic.estimator.output();
        if (out.valid && first_lock < 0) first_lock = i;
        if (i > 200)
        {
            assert(out.valid && out.state == State::periodic);
            const float err = phase_error(out.phase_rad, fmodf(two_pi * t, two_pi));
            error_sq += err * err;
            ++error_count;
            assert(fabsf(out.center - 0.8f) < 0.01f);
            assert(fabsf(out.frequency_hz - 1.0f) < 0.02f);
            assert(out.amplitude > 0.35f && out.amplitude < 0.41f);
            assert(out.confidence > 0.6f && out.confidence <= 1.0f);
        }
    }
    assert(first_lock >= 140 && first_lock < 165); // Two measured complete periods after the first peak.
    assert(periodic.estimator.output().control_valid && periodic.estimator.output().cycles == 6);
    const float rmse_cycles = sqrtf(error_sq / float(error_count)) / two_pi;
    assert(rmse_cycles < 0.055f); // Includes the causal 40 ms filter's phase lag.

    // Repeated controller-loop reads cannot advance phase or manufacture cycles.
    const auto before_duplicate = periodic.estimator.output();
    for (unsigned i = 1; i < 100; ++i)
        assert(!periodic.estimator.update(periodic.last, periodic.us + i * 500));
    assert(periodic.estimator.output().phase_rad == before_duplicate.phase_rad);
    assert(periodic.estimator.output().sequence == before_duplicate.sequence);
    assert(!periodic.estimator.update(periodic.last, periodic.us + 100001));
    assert(periodic.estimator.output().state == State::invalid);

    Stream restamped;
    for (int i = 0; i < 350; ++i) restamped.sine(float(i) * 0.02f);
    assert(restamped.estimator.output().valid);
    Input same_sequence = restamped.last;
    same_sequence.received_us += 20000;
    assert(!restamped.estimator.update(same_sequence, same_sequence.received_us));
    assert(restamped.estimator.output().state == State::invalid);

    // Reacquisition starts from empty history after a missing-feedback interval.
    periodic.sine(10.0f, 1, 0.4f, 0.8f, 0, 150000);
    assert(!periodic.estimator.output().valid);
    for (int i = 1; i < 90; ++i) periodic.sine(10.0f + float(i) * 0.02f);
    assert(!periodic.estimator.output().valid);

    Stream stopped;
    for (int i = 0; i < 350; ++i) stopped.sine(float(i) * 0.02f);
    assert(stopped.estimator.output().valid);
    int stationary_after = -1;
    for (int i = 0; i < 50; ++i)
    {
        stopped.sample(0.8f, 0);
        if (stopped.estimator.output().state == State::stationary && stationary_after < 0)
            stationary_after = i;
    }
    assert(stationary_after >= 0 && stationary_after < 30);
    assert(!stopped.estimator.output().valid && stopped.estimator.output().frequency_hz == 0);
    for (int i = 0; i < 90; ++i) stopped.sine(float(i) * 0.02f);
    assert(!stopped.estimator.output().valid); // Stationary clears captured cycles.

    Stream changed;
    for (int i = 0; i < 350; ++i) changed.sine(float(i) * 0.02f);
    assert(changed.estimator.output().valid);
    ++changed.epoch;
    changed.sample(6.5f, 0);
    assert(!changed.estimator.output().valid);
    assert(changed.estimator.output().epoch == 2);
    assert(changed.estimator.output().frequency_hz == 0);
    assert(changed.estimator.output().filtered_position == 6.5f);

    // Bad position validity / numeric input / sequence replay must invalidate.
    Input bad = changed.last;
    bad.valid = false;
    assert(!changed.estimator.update(bad, changed.us));
    assert(changed.estimator.output().state == State::invalid);
    bad = changed.last;
    bad.position = std::numeric_limits<float>::quiet_NaN();
    assert(!changed.estimator.update(bad, changed.us));
    bad = changed.last;
    bad.velocity = std::numeric_limits<float>::infinity();
    assert(!changed.estimator.update(bad, changed.us));
    changed.sample(0, 0);
    bad = changed.last;
    bad.sequence -= 1;
    bad.received_us += 20000;
    assert(!changed.estimator.update(bad, bad.received_us));
    assert(!changed.estimator.output().valid);
    changed.sample(0, 0);
    bad = changed.last;
    ++bad.sequence;
    assert(!changed.estimator.update(bad, bad.received_us));
    assert(changed.estimator.output().state == State::invalid);
    changed.sample(0, 0);
    bad = changed.last;
    ++bad.sequence;
    --bad.received_us;
    assert(!changed.estimator.update(bad, changed.us));
    assert(changed.estimator.output().state == State::invalid);

    Stream small;
    for (int i = 0; i < 400; ++i) small.sine(float(i) * 0.02f, 1, 0.02f);
    assert(!small.estimator.output().valid); // A small closed loop is not enough activity.

    Stream nonperiodic;
    for (int i = 0; i < 400; ++i) nonperiodic.sample(float(i) * 0.004f, 0.2f);
    assert(!nonperiodic.estimator.output().valid);

    Stream too_fast, too_slow;
    for (int i = 0; i < 1200; ++i)
    {
        too_fast.sine(float(i) * 0.02f, 3.0f);
        too_slow.sine(float(i) * 0.02f, 0.2f);
        assert(!too_fast.estimator.output().valid);
        assert(!too_slow.estimator.output().valid);
    }

    // Phase is not forced forward when direction reverses during a locked cycle.
    Stream reverse;
    for (int i = 0; i < 350; ++i) reverse.sine(float(i) * 0.02f);
    reverse.sample(0.8f, -2.5f);
    const float phase_before_reversal = reverse.estimator.output().phase_rad;
    for (int i = 0; i < 10; ++i) reverse.sample(0.8f + 0.01f * float(i), 1.5f);
    assert(phase_error(reverse.estimator.output().phase_rad, phase_before_reversal) < -0.3f);
    assert(!reverse.estimator.output().control_valid);

    // A 400 ms endpoint pause invalidates both phases, but keeps the
    // period available for validation with the next compatible peak.
    Stream dwell;
    for (int i = 0; i <= 350; ++i) dwell.sine(float(i) * .02f, .5f);
    assert(dwell.estimator.output().valid);
    const uint32_t before_pause_cycles = dwell.estimator.output().cycles;
    for (int i = 0; i < 20; ++i) dwell.sample(0.4f, 0);
    assert(!dwell.estimator.output().valid && dwell.estimator.output().memory);
    assert(!dwell.estimator.output().control_valid);
    assert(dwell.estimator.output().cycles == before_pause_cycles);
    int recovered = -1;
    for (int i = 1; i <= 120; ++i) {
        dwell.sine(7.0f + float(i) * .02f, .5f);
        if (dwell.estimator.output().control_valid && recovered < 0) recovered = i;
    }
    assert(recovered > 0 && recovered < 60); // Next peak, not three new peaks.
    assert(dwell.estimator.output().cycles == before_pause_cycles);
    // 首个正峰只恢复相位，连续摆到下一个正峰才增加一圈。
    for (int i = 121; i <= 160; ++i) dwell.sine(7.0f + float(i) * .02f, .5f);
    assert(dwell.estimator.output().control_valid && dwell.estimator.output().cycles == before_pause_cycles + 1);

    // 谷底短停后回摆到首峰，包含小幅回摆、撤销许可、换段和长停，各情形都不补计。
    enum class Interruption { none, disabled, epoch, long_stop, small_return };
    const Interruption cases[] = {Interruption::none, Interruption::disabled, Interruption::epoch,
                                  Interruption::long_stop, Interruption::small_return};
    for (auto interruption : cases) {
        Stream leg;
        for (int i = 0; i <= 5500; ++i) leg.sine(i*.002f, .5f, .4f, .8f, 0, 2000);
        const auto before = leg.estimator.output().cycles;
        assert(before > 0 && leg.estimator.output().control_valid);
        const int stationary_samples = interruption == Interruption::long_stop ? 510 : 150;
        for (int i = 0; i < stationary_samples; ++i) {
            leg.sample(.4f, 0, 2000);
            if (i == 120 && interruption == Interruption::disabled)
                assert(!leg.estimator.update(leg.last, leg.us, false));
            if (i == 120 && interruption == Interruption::epoch) ++leg.epoch;
            assert(leg.estimator.output().cycles == before);
        }
        assert(!leg.estimator.output().control_valid);
        for (int i = 1; i <= 570; ++i) {
            const float amplitude = interruption == Interruption::small_return ? .25f : .4f;
            leg.sine(11.0f + i*.002f, .5f, amplitude, .4f + amplitude, 0, 2000);
            assert(leg.estimator.output().cycles == before);
        }
        if (interruption == Interruption::none) assert(leg.estimator.output().control_valid);
    }
    Stream wrong_direction;
    for (int i = 0; i <= 350; ++i) wrong_direction.sine(float(i) * .02f, .5f);
    for (int i = 0; i < 20; ++i) wrong_direction.sample(.4f, 0);
    assert(wrong_direction.estimator.output().memory);
    for (int i = 1; i <= 5; ++i) wrong_direction.sample(.4f - .02f * float(i), -1);
    assert(!wrong_direction.estimator.output().memory);
    assert(!wrong_direction.estimator.output().valid && !wrong_direction.estimator.output().control_valid);
    // A reset while paused cannot reuse its cached period or emit an event.
    for (int i = 0; i < 20; ++i) dwell.sample(dwell.last.position, 0);
    ++dwell.epoch;
    dwell.sample(0, 0);
    assert(!dwell.estimator.output().memory && !dwell.estimator.output().control_valid);

    // A raw wrap/backtrack around the anchor must not double-trigger. A
    // large jump invalidates the output until a verified peak reanchors.
    encoder_gait::ControlPhase control;
    control.update(0.0f, 1, .02f, true, true, true);
    assert(control.valid() && control.cycles() == 0);
    for (int i = 1; i < 50; ++i)
        control.update(two_pi * float(i) / 50, 1, .02f, true, false, false);
    control.update(.02f, 1, .02f, true, true, true);
    assert(control.valid() && control.cycles() == 1);
    const float held = control.phase();
    control.update(two_pi - .02f, 1, .02f, true, false, false);
    assert(control.valid() && control.phase() == held);
    control.update(.03f, 1, .02f, true, true, true);
    assert(control.cycles() == 1);
    control.update(2.0f, 1, .02f, true, false, false);
    assert(!control.valid() && control.cycles() == 1);
    control.update(.01f, 1, .02f, true, true, true);
    assert(control.valid() && control.cycles() == 1);

    // Continuous chirp: qdot uses the derivative of its actual input phase.
    Stream variable;
    float chirp_phase = 0;
    for (int i = 0; i < 700; ++i)
    {
        const float f = 0.7f + 0.7f * float(i) / 700.0f;
        chirp_phase += two_pi * f * 0.02f;
        variable.sample(0.2f + 0.4f * cosf(chirp_phase), -two_pi * f * 0.4f * sinf(chirp_phase));
    }
    assert(variable.estimator.output().valid);
    assert(fabsf(variable.estimator.output().frequency_hz - 1.4f) < 0.1f);

    // 一边变速一边缓慢变摆幅和中心，跟踪不中断；突然把周期减半则需要新的周期证据。
    Stream drifting;
    float phase = 0;
    for (int i = 0; i < 1500; ++i) {
        const float ramp = (i < 750 ? i : 1499-i)/749.0f;
        const float rate = (i < 750 ? 1 : -1)/(749.0f*.02f);
        const float f = .8f + .5f*ramp, a = .35f + .15f*ramp, center = .7f + .2f*ramp;
        phase += two_pi*f*.02f;
        drifting.sample(center + a*cosf(phase),
                        .2f*rate + .15f*rate*cosf(phase) - two_pi*f*a*sinf(phase));
        if (i > 300) {
            const auto& estimate = drifting.estimator.output();
            assert(estimate.valid && estimate.control_valid);
            assert(fabsf(estimate.frequency_hz-f) < .12f);
            assert(fabsf(estimate.amplitude-a) < .06f && fabsf(estimate.center-center) < .06f);
        }
    }
    // 在正峰处换速，使相邻两个完整峰间隔分别约 1.25 s 和 0.625 s。
    const float next_peak = (floorf(phase/two_pi) + 1)*two_pi;
    while (phase < next_peak) {
        phase += two_pi*.8f*.02f;
        drifting.sample(.7f + .35f*cosf(phase), -two_pi*.8f*.35f*sinf(phase));
    }
    bool lost = false;
    for (int i = 0; i < 180; ++i) {
        phase += two_pi*1.6f*.02f;
        drifting.sample(.7f + .35f*cosf(phase), -two_pi*1.6f*.35f*sinf(phase));
        if (!drifting.estimator.output().valid) lost = true;
    }
    assert(lost && drifting.estimator.output().control_valid);
    assert(fabsf(drifting.estimator.output().frequency_hz-1.6f) < .04f);

    Stream faster_sampling, jittered_sampling;
    float actual_time = 0;
    const uint32_t intervals[4] = {12000, 28000, 17000, 23000};
    for (int i = 0; i < 700; ++i)
    {
        faster_sampling.sine(float(i) * 0.01f, 1, 0.4f, 0.8f, 0, 10000);
        const uint32_t interval = intervals[i % 4];
        actual_time += float(interval) * 1e-6f;
        jittered_sampling.sine(actual_time, 1, 0.4f, 0.8f, 0, interval);
    }
    assert(faster_sampling.estimator.output().valid && jittered_sampling.estimator.output().valid);
    assert(fabsf(faster_sampling.estimator.output().frequency_hz - 1) < 0.02f);
    assert(fabsf(jittered_sampling.estimator.output().frequency_hz - 1) < 0.02f);
    assert(fabsf(phase_error(jittered_sampling.estimator.output().phase_rad,
        fmodf(two_pi * actual_time, two_pi))) / two_pi < 0.055f);

    Stream wrap;
    wrap.us = 0xffff0000u;
    wrap.seq = 0xffffff80u;
    for (int i = 0; i < 400; ++i) wrap.sine(float(i) * 0.02f);
    assert(wrap.estimator.output().valid);
    assert(fabsf(wrap.estimator.output().frequency_hz - 1) < 0.02f);

    Stream left, right;
    for (int i = 0; i < 400; ++i)
    {
        left.sine(float(i) * 0.02f);
        right.sine(float(i) * 0.02f, 1, 0.4f, -1.2f, encoder_gait::pi);
    }
    assert(left.estimator.output().valid && right.estimator.output().valid);
    const float bilateral_phase_error = fabsf(fabsf(phase_error(left.estimator.output().phase_rad,
        right.estimator.output().phase_rad)) - encoder_gait::pi);
    assert(bilateral_phase_error < 0.02f);
    ++left.epoch;
    left.sample(0, 0);
    assert(!left.estimator.output().valid && right.estimator.output().valid);

    encoder_gait::Config invalid_config;
    invalid_config.min_frequency_hz = 0;
    EncoderGaitEstimator invalid(invalid_config);
    assert(!invalid.update(Input{0, 0, 1, 1, 1, true}, 1));

    printf("PASS: encoder phase, bounded pause memory, direction and peak verification, deduplicated control phase events, sine RMSE %.3f cycles, lock %.2fs.\n",
           rmse_cycles, float(first_lock) * 0.02f);
}
