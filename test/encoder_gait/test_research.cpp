#include "../../src/src/EncoderResearch.h"
#include "../../src/src/MotorCommand.h"
#include <assert.h>
#include <limits>
#include <stdio.h>

int main()
{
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
    const auto actual = motor_command::command_for_output(residual, true, true);
    assert(actual.position == 0 && actual.velocity == 0 && actual.kp == 0 && actual.kd == 0 && actual.torque == 0);
    motor_command::Packed packed;
    assert(motor_command::pack(actual, {12.5f, 30, 500, 5, 32}, true, false, 1.0621f, packed));
    assert(packed.bytes[0] == 0 && packed.bytes[1] == 0 && packed.bytes[2] == 0);
    assert(packed.output_torque == 0);
    auto bad = residual;
    bad.position = bad.torque = std::numeric_limits<float>::quiet_NaN();
    assert(motor_command::pack(motor_command::command_for_output(bad, true, true),
        {12.5f, 30, 500, 5, 32}, true, false, 1.0621f, packed));
    assert(packed.output_torque == 0);
    // Ordinary allowed controllers retain their caller's complete command.
    const auto ordinary = motor_command::command_for_output(residual, true, false);
    assert(ordinary.kp == 100 && ordinary.kd == 3 && ordinary.torque == residual.torque);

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
    puts("PASS: shared encoder study, mode/parameter/invalid/pause boundaries and full MIT zero-output override with residual/NaN commands.");
}
