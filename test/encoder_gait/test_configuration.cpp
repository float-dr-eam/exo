#include "../../src/src/SideData.h"
#include "../../src/src/ExoData.h"
#include <assert.h>
#include <stdio.h>

DataTestSerial Serial;

int main()
{
    ControlLink link;
    assert(!link.fresh(0) && !link.report_due(false,0) && link.report_due(true,0));
    link.record(true, 0xffffff00u);
    assert(!link.report_due(true,link.last_ms+99) && link.report_due(true,link.last_ms+100));
    assert(link.report_due(false,link.last_ms+1));
    assert(link.fresh(link.last_ms+350) && !link.fresh(link.last_ms+351));
    link.record(false,link.last_ms+1);
    assert(!link.fresh(link.last_ms) && !link.report_due(false,link.last_ms+1000));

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
    right.hip.controller.controller = uint8_t(config_defs::hip_controllers::dofc);
    assert(right.hip.controller.controller == 11 && !right.uses_fsr());
    assert(right.hip.controller.get_parameter_length() == 4);
    assert(ControllerData::get_parameter_bounds_for(config_defs::JointType::hip, 11, 0,
        &lower, &upper, &integer_only) && lower == 0 && upper == 10 && !integer_only);
    assert(ControllerData::get_parameter_bounds_for(config_defs::JointType::hip, 11, 3,
        &lower, &upper, &integer_only) && lower == 0 && upper == 1 && !integer_only);
    assert(!ControllerData::get_parameter_bounds_for(config_defs::JointType::hip, 11, 4,
        &lower, &upper, &integer_only));
    for (unsigned i=0; i<4; ++i) right.hip.controller.parameters[i] = float(i+1) / 4;
    const auto p = right.hip.controller.encoder_parameters();
    assert(p.dofc_gain == .25f && p.delay_ms == .5f && p.filter_ms == .75f && p.max_torque_nm == 1);
    assert(right.hip.encoder_mode() == encoder_research::Mode::assist);
    assert(left.hip.encoder_mode() == encoder_research::Mode::shadow);
    right.ankle.controller.controller = 11;
    assert(right.ankle.controller.encoder_mode() == encoder_research::Mode::off);
    puts("PASS: production SideData/ControllerData registration, no-FSR request filtering, mixed-joint FSR retention and Step parameter semantics.");
}
