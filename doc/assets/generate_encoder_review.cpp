// Synthetic inputs through the production headers; no Arduino, CAN or hardware.
#include "../../src/src/EncoderResearch.h"
#include "../../src/src/MotorPosition.h"
#include "../../src/src/MotorCommand.h"
#include <assert.h>
#include <stdio.h>

int main(int argc, char** argv)
{
    if (argc != 3) return 2;
    FILE* replay = fopen(argv[1], "w");
    FILE* delay = fopen(argv[2], "w");
    if (!replay || !delay) return 3;
    fprintf(replay, "t,q_l,q_r,raw_l,pr_l,epoch_l,pv_l,phase_l,ok_l,state_l,hz_l,phase_r,ok_r,theory_l,theory_ok,theory_active,default_theory,shadow_command\n");
    encoder_research::Engine engine, zero_gain_engine;
    encoder_research::Data result, zero_gain_result;
    encoder_research::Parameters params, zero_gain;
    params.dofc_gain = 0.5f; // Illustration only; the deployed CSV defaults to zero.
    motor_feedback::PositionReference left_ref, right_ref;
    for (uint32_t i = 0; i <= 700; ++i) {
        const float t = float(i) * 0.02f;
        const uint32_t time = 1000 + i * 20000;
        const float q = i < 600 ? 0.4f * sinf(encoder_gait::two_pi * t) : 0.0f;
        const float v = i < 600 ? 0.4f * encoder_gait::two_pi * cosf(encoder_gait::two_pi * t) : 0.0f;
        const float raw_left = 4.0f + q + (i >= 350 ? encoder_gait::two_pi : 0.0f);
        left_ref.update(raw_left, v, true, time);
        right_ref.update(-2.0f - q, -v, true, time);
        const auto lp = left_ref.point(time), rp = right_ref.point(time);
        const encoder_gait::Input left{lp.relative, v, i + 1, lp.epoch, time, lp.valid};
        const encoder_gait::Input right{rp.relative, -v, i + 1, rp.epoch, time, rp.valid};
        engine.update(left, right, true, true, params, params, true, time, result);
        zero_gain_engine.update(left, right, true, true, zero_gain, zero_gain, true, time, zero_gain_result);
        const motor_command::Command residual{1, 2, 100, 3, result.dofc.left_torque};
        const auto shadow = motor_command::command_for_output(residual, true, true);
        assert(shadow.position == 0 && shadow.velocity == 0 && shadow.kp == 0 && shadow.kd == 0 && shadow.torque == 0);
        fprintf(replay, "%.6f,%.8f,%.8f,%.8f,%.8f,%lu,%u,%.8f,%u,%u,%.8f,%.8f,%u,%.8f,%u,%u,%.8f,%.8f\n",
            t, q, -q, raw_left, lp.relative, (unsigned long)lp.epoch, unsigned(lp.valid),
            result.left.phase_rad, unsigned(result.left.valid), unsigned(result.left.state),
            result.left.frequency_hz, result.right.phase_rad, unsigned(result.right.valid),
            result.dofc.left_torque, unsigned(result.dofc.valid), unsigned(result.dofc.active),
            zero_gain_result.dofc.left_torque, shadow.torque);
    }
    fprintf(delay, "t,q_l,q_r,tau_0,tau_100,tau_250\n");
    encoder_dofc::Baseline models[3];
    for (uint32_t j = 0; j < 3; ++j) {
        encoder_dofc::Config c;
        c.gain = 0.5f;
        c.delay_us = j == 0 ? 0 : j == 1 ? 100000 : 250000;
        models[j].configure(c);
    }
    for (uint32_t i = 0; i <= 250; ++i) {
        const float t = float(i) * 0.02f;
        encoder_dofc::Sample left, right;
        left.position = 0.4f * sinf(encoder_gait::two_pi * t);
        left.velocity = 0.4f * encoder_gait::two_pi * cosf(encoder_gait::two_pi * t);
        left.sequence = i + 1; left.epoch = 1; left.received_us = 1000 + i * 20000; left.valid = true;
        right = left; right.position = -left.position; right.velocity = -left.velocity;
        encoder_dofc::Output out[3];
        for (uint32_t j = 0; j < 3; ++j) out[j] = models[j].update(left, right, left.received_us);
        fprintf(delay, "%.6f,%.8f,%.8f,%.8f,%.8f,%.8f\n", t, left.position, right.position,
            out[0].left_torque, out[1].left_torque, out[2].left_torque);
    }
    fclose(replay); fclose(delay);
    return 0;
}
