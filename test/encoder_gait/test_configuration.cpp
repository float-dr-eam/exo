#include "../../src/src/SideData.h"
#include <assert.h>
#include <stdio.h>

DataTestSerial Serial;

int main()
{
    uint8_t config[ini_config::number_of_keys] = {};
    config[config_defs::exo_side_idx] = uint8_t(config_defs::exo_side::bilateral);
    config[config_defs::hip_idx] = uint8_t(config_defs::motor::AK70v3);
    for (int index : {config_defs::knee_idx, config_defs::ankle_idx, config_defs::elbow_idx,
                       config_defs::arm_1_idx, config_defs::arm_2_idx})
        config[index] = uint8_t(config_defs::motor::not_used);
    config[config_defs::exo_hip_default_controller_idx] = uint8_t(config_defs::hip_controllers::encoder_shadow);
    SideData left(true, config), right(false, config);
    assert(left.encoder_research_mode() && right.encoder_research_mode());
    assert(!left.uses_fsr() && !right.uses_fsr());
    left.request_fsr_calibration(false);
    left.request_fsr_calibration(true);
    assert(!left.reset_fsr_calibration && !left.do_calibration_toe_fsr && !left.do_calibration_heel_fsr);
    assert(!left.do_calibration_refinement_toe_fsr && !left.do_calibration_refinement_heel_fsr);

    // A mixed side retains FSR even when its hip is a zero-output study.
    left.ankle.is_used = true;
    assert(!left.encoder_research_mode() && left.uses_fsr());
    left.request_fsr_calibration(false);
    left.request_fsr_calibration(true);
    assert(left.reset_fsr_calibration && left.do_calibration_toe_fsr && left.do_calibration_heel_fsr);
    assert(left.do_calibration_refinement_toe_fsr && left.do_calibration_refinement_heel_fsr);

    // Returning the hip-only side to Step preserves the legacy FSR workflow.
    right.hip.controller.controller = uint8_t(config_defs::hip_controllers::step);
    assert(right.uses_fsr() && !right.encoder_research_mode());
    right.request_fsr_calibration(false);
    assert(right.do_calibration_toe_fsr && right.do_calibration_heel_fsr);

    assert(left.hip.controller.get_parameter_length() == 3);
    assert(right.hip.controller.get_parameter_length() == controller_defs::step::num_parameter);
    float lower = 0, upper = 0;
    bool integer_only = true;
    assert(ControllerData::get_parameter_bounds_for(config_defs::JointType::hip, 10, 0,
        &lower, &upper, &integer_only));
    assert(lower == 0 && upper == 10 && !integer_only);
    assert(ControllerData::get_parameter_bounds_for(config_defs::JointType::hip, 10, 1,
        &lower, &upper, &integer_only));
    assert(lower == 0 && upper == 500);
    assert(!ControllerData::get_parameter_bounds_for(config_defs::JointType::hip, 10, 3,
        &lower, &upper, &integer_only));
    puts("PASS: production SideData/ControllerData registration, no-FSR request filtering, mixed-joint FSR retention and Step parameter semantics.");
}
