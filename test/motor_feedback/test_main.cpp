#include "../../src/src/MotorFeedback.h"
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

int main()
{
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
            put_be16(frame, int32_t(900 * profile.internal_ratio));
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
                put_be16(frame, int32_t(step * profile.internal_ratio));
                assert(decode_v3(frame, profile, flip, sample));
                if (step)
                    near((sample.position - previous.position) / 0.01f, sample.velocity, 0.008f);
                previous = sample;
            }
        }
    }
    Sample sample;
    assert(!decode_v3(frame, V3Profile{0, 9, 9}, false, sample));

    TorqueEstimate estimate;
    assert(!estimate.fresh(0));
    estimate.update(1, 1.431f, 1000);
    near(estimate.raw, 1.431f); near(estimate.smoothed, 1.431f);
    estimate.update(0, 1.431f, 11000);
    near(estimate.smoothed, 0.954f);
    assert(estimate.sequence == 2);
    assert(estimate.fresh(111000));
    assert(!estimate.fresh(111001));
    estimate.update(-1, 1.431f, 111002);
    near(estimate.smoothed, -1.431f); // No stale filter tail after reacquisition.
    estimate.last_us = 0xfffffff0u;
    assert(estimate.fresh(0x10u)); // micros() wraparound.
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
    puts("PASS: V3 signed boundaries, both models/directions, static/slow synthetic frames, no clipping, filter/freshness/gearing, 11/13 sample packets and buffer guards");
}
