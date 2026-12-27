// 输入来自同一轮的双髋快照，走与 Exo 相同的 Engine 入口，核对接入后的左右侧映射。
#include "EncoderResearch.h"
#include <cstdio>

using encoder_gait::AnglePhase;

static bool read_hip(encoder_gait::Input& hip)
{
    unsigned valid;
    if (std::scanf("%u%u%u%u%f%f", &hip.sequence, &hip.epoch, &hip.received_us, &valid,
                   &hip.position, &hip.velocity) != 6) return false;
    hip.valid = valid != 0;
    return true;
}

static void print_phase(const AnglePhase::Result& phase)
{
    const float hz = phase.period_s > 0 ? 1.0f / phase.period_s : 0;
    std::printf(" %d %.7f %.7f %u", phase.valid, phase.phase_rad, hz, phase.cycles);
}

int main()
{
    encoder_research::Engine engine;
    encoder_research::Data data;
    encoder_gait::Input left{}, right{};
    unsigned now, allowed;
    while (std::scanf("%u%u", &now, &allowed) == 2)
    {
        if (!read_hip(left) || !read_hip(right)) return 1;
        engine.update_phases(left, right, true, true, allowed != 0, now, data);
        print_phase(data.left_symmetric);
        print_phase(data.left_gc);
        print_phase(data.right_symmetric);
        print_phase(data.right_gc);
        std::putchar('\n');
    }
}
