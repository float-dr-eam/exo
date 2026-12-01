#include "../../src/src/EncoderResearch.h"
#include "../../src/src/MotorCommand.h"
#include <assert.h>
#include <limits>
#include <stdio.h>

static void powered_hips()
{
    using namespace encoder_research;
    Engine observers, shadow;
    encoder_dofc::BilateralDofc pair;
    Data out, reference;
    Parameters p;
    p.dofc_gain = 0.5f;
    p.max_torque_nm = 0.5f;
    encoder_gait::EncoderGaitEstimator phase_only;
    encoder_gait::Input left{0,0,0,2,0,true}, right = left;
    float peak = 0;
    uint32_t pass = UINT32_MAX - 20;
    for (uint32_t i = 1; i <= 3100; ++i) {
        float phase = encoder_gait::two_pi * float(i) * .002f;
        left.position = 1.25f * cosf(phase);
        left.velocity = -1.25f * encoder_gait::two_pi * sinf(phase);
        right.position = -left.position;
        right.velocity = -left.velocity;
        left.sequence = right.sequence = i;
        left.received_us = right.received_us = i*2000;
        if (i == 1600) p.dofc_gain = 1.5f;
        const uint32_t now = left.received_us;
        phase_only.update(left,now,true);
        ++pass;
        assert(!pair.current_pass(pass));
        pair.update(pass,dofc_sample(left),dofc_sample(right),true,p,p,true,now);
        // 整个前半程都不运行实输出对应的 G/GC 观察器。
        if (i >= 1600)
            observers.update_phases(left,right,true,true,true,now,out);
        shadow.update(left,right,true,true,p,p,true,now,reference);
        const bool first_left = i % 2 == 0;
        const float first = pair.command(first_left);
        assert(pair.current_pass(pass));
        auto newer = dofc_sample(left);
        newer.sequence++;
        newer.position += .1f;
        newer.received_us = now + 1;
        pair.update(pass,newer,dofc_sample(right),true,p,p,true,now+1);
        assert(pair.command(!first_left) == -first && pair.command(first_left) == first);
        assert(pair.output().received_us == reference.dofc.received_us);
        assert(pair.output().valid == reference.dofc.valid && pair.command(true) == reference.dofc.left_torque);
        assert(reference.left.phase_rad == phase_only.output().phase_rad && reference.left.cycles == phase_only.output().cycles);
        assert(!out.dofc.valid);
        assert(fabsf(first) <= .5f);
        if (first != 0) assert(pair.send_permitted(pass,newer,dofc_sample(right),true,now+1));
        peak = fmaxf(peak,fabsf(first));
    }
    assert(peak == .5f && pair.output().valid && out.left.valid);
    const uint32_t now = left.received_us;
    // A new epoch or stale input between the left and right send cancels the pair.
    ++right.epoch;
    assert(!pair.send_permitted(pass,dofc_sample(left),dofc_sample(right),true,now) && pair.locked());
    assert(pair.command(false)==0 && !pair.output().valid);
    pair.update(++pass,dofc_sample(left),dofc_sample(right),true,p,p,true,now+1);
    assert(pair.command(false)==0 && pair.locked());
    pair.disarm();
    assert(!pair.locked() && !pair.current_pass(pass) && pair.command(true)==0);
    pair.update(++pass,dofc_sample(left),dofc_sample(right),false,p,p,true,now+2);
    assert(!pair.configured() && pair.command(true)==0);
    auto other = p;
    other.max_torque_nm = 0.2f;
    pair.update(++pass,dofc_sample(left),dofc_sample(right),true,p,other,true,now+3);
    assert(!pair.configured() && pair.command(true)==0);

    for (int i = 0; i<20; ++i) {
        left.position += .02f;
        right.position -= .02f;
        left.velocity = 1; right.velocity = -1;
        left.received_us = right.received_us += 10000;
        ++left.sequence; ++right.sequence;
        pair.update(++pass,dofc_sample(left),dofc_sample(right),true,p,p,true,left.received_us);
    }
    assert(pair.output().valid);
    const auto l = dofc_sample(left), r = dofc_sample(right);
    auto gap = pair, link_loss = pair;
    gap.update(pass+2,l,r,true,p,p,true,left.received_us);
    assert(gap.locked() && !gap.output().valid && gap.command(false)==0);
    assert(!link_loss.send_permitted(pass,l,r,false,left.received_us) && link_loss.locked());
    assert(!pair.send_permitted(pass+1,l,r,true,left.received_us));
    assert(!pair.send_permitted(pass,l,r,true,left.received_us+100001) && pair.locked());
    shadow.clear_shadow(reference);
    assert(!reference.dofc.valid && !reference.pair_parameters_valid);
    shadow.update(left,right,true,true,p,p,true,left.received_us,reference);
    assert(!reference.dofc.warmed_up);
}

struct OrdinaryPolicy : motor_command::OutputPolicy {};
struct TestPolicy : motor_command::OutputPolicy {
    bool allow = false;
    mutable bool rejected = false;
    motor_command::Command filter_motor_command(const motor_command::Command& c, uint32_t) const override {
        return motor_command::matched_feedforward(c.torque, .5f, 2, allow);
    }
    void on_rejected_torque() const override { rejected = true; }
};

int main()
{
    powered_hips();
    encoder_research::Engine engine;
    encoder_research::Data result;
    encoder_research::Parameters params;
    params.dofc_gain = 0.5f;
    encoder_gait::Input left{0, 0, 0, 1, 0, true}, right = left;
    float max_theory = 0;
    for (uint32_t i = 0; i < 400; ++i) {
        const float phase = encoder_gait::two_pi * float(i) * 0.02f;
        left.position = 0.4f * cosf(phase);
        left.velocity = -0.4f * encoder_gait::two_pi * sinf(phase);
        right.position = -left.position;
        right.velocity = -left.velocity;
        left.sequence = right.sequence = i + 1;
        left.received_us = right.received_us = 1000 + i * 20000;
        engine.update(left, right, true, true, params, params, true, left.received_us, result);
        max_theory = fmaxf(max_theory, fabsf(result.dofc.left_torque));
    }
    assert(result.left.valid && result.right.valid && result.pair_parameters_valid);
    assert(result.dofc.valid && max_theory > 0.1f);

    // A theoretically nonzero result cannot reach an actuator through shadow.
    const motor_command::Command residual{1, 2, 100, 3, result.dofc.left_torque};
    motor_command::OutputBinding binding;
    // No policy yet, or a live ID that changed since selection: suppress every field.
    const auto actual = binding.filter(10, true, residual, 0);
    assert(actual.position == 0 && actual.velocity == 0 && actual.kp == 0 && actual.kd == 0 && actual.torque == 0);
    motor_command::Packed packed;
    assert(motor_command::pack(actual, {12.5f, 30, 500, 5, 32}, true, false, 1.0621f, packed));
    assert(packed.bytes[0] == 0 && packed.bytes[1] == 0 && packed.bytes[2] == 0);
    assert(packed.output_torque == 0);
    auto bad = residual;
    bad.position = bad.torque = std::numeric_limits<float>::quiet_NaN();
    assert(motor_command::pack(binding.filter(10, true, bad, 0),
        {12.5f, 30, 500, 5, 32}, true, false, 1.0621f, packed));
    assert(packed.output_torque == 0);
    // Ordinary allowed controllers retain their caller's complete command.
    OrdinaryPolicy standard;
    TestPolicy guarded;
    binding.select(6, standard);
    const auto ordinary = binding.filter(6,false,residual,0);
    assert(ordinary.kp == 100 && ordinary.kd == 3 && ordinary.torque == residual.torque);
    assert(binding.filter(11,true,residual,0).kp == 0 && binding.filter(11,true,residual,0).torque == 0);
    binding.select(11,guarded);
    auto request = residual;
    request.torque = .25f;
    assert(binding.filter(11,true,request,0).torque == 0);
    guarded.allow = true;
    const auto ff = binding.filter(11,true,request,0);
    assert(ff.torque == .25f && ff.kp == 0 && ff.kd == 0 && ff.position == 0 && ff.velocity == 0);
    request.torque = -.25f;
    assert(binding.filter(11,true,request,0).torque == 0 && binding.filter(11,true,bad,0).torque == 0);
    binding.on_rejected_torque();
    assert(guarded.rejected);

    // Pause cancels theory without depending on a new feedback packet.
    engine.update(left, right, true, true, params, params, false, left.received_us + 1, result);
    assert(!result.dofc.valid && result.dofc.left_torque == 0 && result.left.valid);
    assert(!result.left.control_valid && !result.right.control_valid);
    engine.update(left, right, true, true, params, params, true, left.received_us + 1, result);
    assert(!result.left.control_valid && !result.right.control_valid);
    // Invalid left samples do not destroy the right estimator, but cancel coupling.
    left.valid = false;
    engine.update(left, right, true, true, params, params, true, right.received_us + 2, result);
    assert(!result.left.valid && result.right.valid && !result.dofc.valid);

    left.valid = true;
    auto different = params;
    different.delay_ms += 1;
    engine.update(left, right, true, true, params, different, true, right.received_us + 3, result);
    assert(!result.pair_parameters_valid && !result.dofc.valid);
    engine.update(left, right, false, false, params, params, true, right.received_us + 4, result);
    assert(!result.left_selected && !result.right_selected && !result.left.valid && !result.right.valid);
    // Re-entering the same reference epoch must reacquire after mode selection.
    engine.update(left, right, true, true, params, params, true, right.received_us + 5, result);
    assert(!result.left.valid && !result.right.valid);
    params.dofc_gain = std::numeric_limits<float>::infinity();
    engine.update(left, right, true, true, params, params, true, right.received_us + 6, result);
    assert(!result.pair_parameters_valid && !result.dofc.valid && result.dofc.left_torque == 0);
    puts("PASS: bilateral powered DOFC, independent phase, gain and torque limit, stale input and epoch latch, link expiry, and shadow MIT zero.");
}
