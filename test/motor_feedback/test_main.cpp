#include "../../src/src/MotorFeedback.h"
#include "../../src/src/MotorCommand.h"
#include "../../src/src/RealTimePacket.h"
#include <assert.h>
#include <stdio.h>
#include <limits>
#include <initializer_list>

using namespace motor_feedback;

static void put_be16(uint8_t* bytes, int32_t value)
{
    const uint16_t bits = uint16_t(value);
    bytes[0] = uint8_t(bits >> 8);
    bytes[1] = uint8_t(bits);
}
static void near(float a, float b, float tolerance = 0.00001f) { assert(fabs(a - b) < tolerance); }

static void test_zero_frame()
{
    struct Frame {
        uint32_t id;
        struct { bool extended; } flags;
        uint8_t len, buf[8];
    };
    for (uint8_t id : {65, 33})
    {
        const auto v3 = motor_command::zero_frame<Frame>(id, true);
        assert(v3.flags.extended && v3.id == (id == 65 ? 0x541u : 0x521u));
        assert(v3.len == 1 && v3.buf[0] == 0);
        const auto legacy = motor_command::zero_frame<Frame>(id, false);
        assert(!legacy.flags.extended && legacy.id == id && legacy.len == 8);
        for (unsigned i = 0; i < 7; ++i) assert(legacy.buf[i] == 0xFF);
        assert(legacy.buf[7] == 0xFE);
    }
}

int main()
{
    test_zero_frame();
    uint8_t frame[8] = {0};
    for (int32_t count : {-32768, -1, 0, 1, 32767})
    {
        put_be16(frame, count);
        assert(signed_be16(frame) == count);
    }
    for (auto model : {V3Model::ak60_6, V3Model::ak70_9})
    {
        const auto profile = profile_for(model);
        assert(profile.pole_pairs == (model == V3Model::ak60_6 ? 14 : 21));
        assert(profile.internal_ratio == (model == V3Model::ak60_6 ? 6 : 9));
        for (bool flip : {false, true})
        {
            const float sign = flip ? -1.0f : 1.0f;
            Sample sample;
            assert(decode_v3(frame, profile, flip, sample));
            // Zero feedback remains zero, in either direction convention.
            for (auto& b : frame) b = 0;
            assert(decode_v3(frame, profile, flip, sample));
            near(sample.position, 0); near(sample.velocity, 0); near(sample.current, 0);
            // 90 degrees at the module output, 60 RPM at the module output.
            assert(profile.position_ratio == 1.0f);
            put_be16(frame, 900); // Status position field: 0.1 output degree/count.
            put_be16(frame + 2, int32_t(6 * profile.pole_pairs * profile.internal_ratio));
            put_be16(frame + 4, 100);
            assert(decode_v3(frame, profile, flip, sample));
            near(sample.position, sign * pi / 2);
            near(sample.velocity, sign * 2 * pi);
            near(sample.current, sign);
            // Receive limits do not hide values above MIT send limits.
            put_be16(frame + 2, 30000);
            put_be16(frame + 4, -4000);
            assert(decode_v3(frame, profile, flip, sample));
            assert(fabs(sample.velocity) > 30.0f);
            near(sample.current, -40.0f * sign);
            // Position and velocity stay consistent during a synthetic slow
            // output rotation, allowing for the 10 ERPM wire quantization.
            const float erpm = 10.0f / 6.0f * profile.pole_pairs * profile.internal_ratio;
            put_be16(frame + 2, int32_t(round(erpm / 10.0f)));
            Sample previous = {};
            for (int step = 0; step < 20; ++step)
            {
                put_be16(frame, step);
                assert(decode_v3(frame, profile, flip, sample));
                if (step)
                    near((sample.position - previous.position) / 0.01f, sample.velocity, 0.008f);
                previous = sample;
            }
        }
    }
    Sample sample;
    assert(!decode_v3(frame, V3Profile{0, 9, 9}, false, sample));

    // A mode/config response with the same node ID is not a torque sample.
    assert(accepts_v3_frame(0x2941, 65, 8, true, false));
    assert(accepts_v3_frame(0x2921, 33, 8, true, false));
    assert(!accepts_v3_frame(0x2941, 33, 8, true, false));
    assert(!accepts_v3_frame(0x0841, 65, 8, true, false));
    assert(!accepts_v3_frame(0x2941, 65, 6, true, false));
    assert(!accepts_v3_frame(0x2941, 65, 8, false, false));
    assert(!accepts_v3_frame(0x2941, 65, 8, true, true));

    // Decode the actual outgoing field independently of the packer. A 1 N.m
    // request must occupy 1/32 of AK70's torque range, not (1/Kt)/23.8.
    const auto unpack = [](uint32_t code, float maximum, uint8_t bits) {
        return float(code) * (2.0f * maximum) / float((uint32_t(1) << bits) - 1) - maximum;
    };
    for (const auto limits : {motor_command::Limits{12.5f, 60.0f, 500.0f, 5.0f, 12.0f},
                              motor_command::Limits{12.5f, 30.0f, 500.0f, 5.0f, 32.0f}}) {
        for (bool flip : {false, true}) {
            motor_command::Packed packed;
            assert(motor_command::pack({0.75f, -1.5f, 10.0f, 0.5f, 1.0f}, limits,
                                        true, flip, 1.0621f, packed));
            const uint32_t torque_code = ((packed.bytes[6] & 0xF) << 8) | packed.bytes[7];
            const uint32_t position_code = (packed.bytes[3] << 8) | packed.bytes[4];
            const uint32_t velocity_code = (packed.bytes[5] << 4) | (packed.bytes[6] >> 4);
            const uint32_t kp_code = (packed.bytes[0] << 4) | (packed.bytes[1] >> 4);
            const uint32_t kd_code = ((packed.bytes[1] & 0xF) << 8) | packed.bytes[2];
            const float sign = flip ? -1.0f : 1.0f;
            near(unpack(torque_code, limits.feedforward, 12), sign, 2 * limits.feedforward / 4095 + 0.00001f);
            near(unpack(position_code, limits.position, 16), sign * 0.75f, 0.0004f);
            near(unpack(velocity_code, limits.velocity, 12), sign * -1.5f, 2 * limits.velocity / 4095 + 0.00001f);
            near(float(kp_code) * 500 / 4095, 10, 500.0f / 4095);
            near(float(kd_code) * 5 / 4095, 0.5f, 5.0f / 4095);
            near(packed.output_torque, sign);
            // V3 torque bytes are independent of the feedback torque constant.
            motor_command::Packed other_kt;
            assert(motor_command::pack({0.75f, -1.5f, 10, 0.5f, 1}, limits, true, flip, 0.5994f, other_kt));
            for (int n = 0; n < 8; ++n) assert(packed.bytes[n] == other_kt.bytes[n]);
            assert(motor_command::pack({0, 0, 0, 0, 100}, limits, true, flip, 1.0621f, packed));
            assert((((packed.bytes[6] & 0xF) << 8) | packed.bytes[7]) == (flip ? 0 : 4095));
            // Pause's final zero command also clears position/velocity gains.
            assert(motor_command::pack({}, limits, true, flip, 1.0621f, packed));
            assert(packed.bytes[0] == 0 && packed.bytes[1] == 0 && packed.bytes[2] == 0);
            near(packed.output_torque, 0);
            assert(!motor_command::pack({0, 0, 0, 0, std::numeric_limits<float>::quiet_NaN()}, limits,
                                         true, flip, 1.0621f, packed));
        }
    }
    // Legacy MIT keeps its current units and original byte layout.
    motor_command::Packed legacy;
    assert(motor_command::pack({0.75f, -1.5f, 10, 0.5f, 2}, {12.5f, 23.04f, 500, 5, 13.5f},
                                false, false, 1.035f, legacy));
    const uint32_t legacy_current = ((legacy.bytes[6] & 0xF) << 8) | legacy.bytes[7];
    near(unpack(legacy_current, 13.5f, 12), 2 / 1.035f, 27.0f / 4095);
    near(unpack((legacy.bytes[0] << 8) | legacy.bytes[1], 12.5f, 16), 0.75f, 0.0004f);
    near(legacy.output_torque, 2);

    // Output permission is independent of feedback freshness. Pauses, disabled
    // controllers, inactive trials and latched faults must produce a zero frame
    // after active output, with retries if the driver could not accept it.
    assert(motor_command::output_allowed(true, true, false, false, false));
    assert(!motor_command::output_allowed(false, true, false, false, false));
    assert(!motor_command::output_allowed(true, false, false, false, false));
    assert(!motor_command::output_allowed(true, true, true, false, false));
    assert(!motor_command::output_allowed(true, true, false, true, false));
    assert(!motor_command::output_allowed(true, true, false, false, true));
    for (int accepted : {1, -1}) {
        motor_command::OutputGate gate;
        assert(!gate.should_send(false));
        assert(gate.should_send(true));
        gate.submitted(true, accepted);
        assert(gate.should_send(false));
        gate.submitted(false, 0); // Pause's zero frame was rejected: retry.
        assert(gate.should_send(false));
        gate.submitted(false, accepted);
        assert(!gate.should_send(false)); // Accepted zero is not replayed forever.
        assert(gate.should_send(true)); // Explicit resume remains possible.
    }

    TorqueEstimate estimate;
    assert(!estimate.fresh(0));
    assert(estimate.response_state(0) == ResponseState::never_received);
    estimate.update(1, 1.431f, 1000);
    near(estimate.raw, 1.431f); near(estimate.smoothed, 1.431f);
    estimate.update(0, 1.431f, 11000);
    near(estimate.smoothed, 0.954f);
    assert(estimate.sequence == 2);
    assert(estimate.fresh(111000));
    assert(!estimate.fresh(111001));
    assert(estimate.response_state(111000) == ResponseState::fresh);
    assert(estimate.response_state(111001) == ResponseState::stale);
    estimate.update(-1, 1.431f, 111002);
    near(estimate.smoothed, -1.431f); // No stale filter tail after reacquisition.
    estimate.last_us = 0xfffffff0u;
    assert(estimate.fresh(0x10u)); // micros() wraparound.
    assert(estimate.response_state(0x10u) == ResponseState::fresh);
    // A zero/constant-current stream is healthy when real new frames arrive.
    TorqueEstimate constant;
    for (uint32_t time = 1000; time <= 100000; time += 1000) {
        constant.update(0, 1.0621f, time);
        assert(constant.response_state(time) == ResponseState::fresh);
    }
    assert(constant.response_state(200001) == ResponseState::stale);
    assert(torque_source(true, false, false) == TorqueSource::unavailable);
    assert(torque_source(true, false, true) == TorqueSource::estimated);
    assert(torque_source(true, true, false) == TorqueSource::sensor);
    assert(torque_source(false, true, true) == TorqueSource::unavailable);
    near(select_torque(TorqueSource::estimated, 99, 1.431f, 2), 2.862f);
    near(select_torque(TorqueSource::sensor, -2, 1.431f, 2), -2);
    near(select_torque(TorqueSource::unavailable, 99, 99, 2), 0);

    struct { uint8_t before = 0xab; uint8_t data[real_time_packet::max_bytes]; uint8_t after = 0xcd; } bytes;
    struct { float before = 99; float data[real_time_packet::max_samples]; float after = 77; } result;
    float values[13] = {-1.43f, 1, 2.86f, -1, 0.4f, 0.5f, 0.6f, 0.7f, 0.8f, 0.9f, 12, 2, 1};
    for (uint8_t count : {uint8_t(11), uint8_t(13)})
    {
        const auto size = real_time_packet::pack(values, count, bytes.data);
        assert(size == size_t(2 + 2 * count));
        uint8_t decoded_count = 0;
        assert(real_time_packet::unpack(bytes.data, size, result.data, decoded_count));
        assert(decoded_count == count);
        for (int i = 0; i < count; ++i) near(result.data[i], values[i], 0.011f);
        assert(bytes.before == 0xab && bytes.after == 0xcd && result.before == 99 && result.after == 77);
        assert(!real_time_packet::unpack(bytes.data, size - 1, result.data, decoded_count));
        bytes.data[1] = count + 2; // Old ambiguous header must not overrun.
        assert(!real_time_packet::unpack(bytes.data, size, result.data, decoded_count));
    }
    assert(real_time_packet::pack(values, 14, bytes.data) == 0);
    assert(real_time_packet::pack(values, 0, bytes.data) == 0);
    values[0] = std::numeric_limits<float>::infinity();
    assert(real_time_packet::pack(values, 13, bytes.data) == 0);
    values[0] = 400;
    assert(real_time_packet::pack(values, 13, bytes.data) == 0);
    float hip[13] = {0.125f, 0.25f, -0.125f, -0.25f, 0, 0.5f, 0, 0.75f, -1, 1023};
    assert(!real_time_packet::pack(hip, 13, bytes.data));
    hip[7] = std::numeric_limits<float>::quiet_NaN();
    assert(real_time_packet::mark_unavailable_hip_fsr(hip) == ((1u << 7) | (1u << 9)));
    assert(hip[7] == -1 && hip[9] == -1 && hip[5] == 0.5f && hip[3] == -0.25f);
    assert(real_time_packet::pack(hip, 13, bytes.data) == 28);
    hip[3] = 400;
    assert(!real_time_packet::mark_unavailable_hip_fsr(hip));
    assert(!real_time_packet::pack(hip, 13, bytes.data));
    puts("PASS: V3 torque units, legacy current, zero command retry/gates, status filter, output 90deg/ERPM, response states, directions, freshness and packets");
}
