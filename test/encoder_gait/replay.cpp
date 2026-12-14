// Feed paired, timestamped encoder snapshots from stdin. The same driver
// compiles against the baseline and current headers for paired comparisons.
#include "EncoderResearch.h"
#include <stdio.h>

static bool read_sample(encoder_gait::Input& sample)
{
    unsigned seq, epoch, received, valid;
    if (scanf("%f %f %u %u %u %u", &sample.position, &sample.velocity,
              &seq, &epoch, &received, &valid) != 6) return false;
    sample.sequence = seq;
    sample.epoch = epoch;
    sample.received_us = received;
    sample.valid = valid != 0;
    return true;
}

int main()
{
    encoder_research::Engine engine;
    encoder_research::Parameters params;
    encoder_research::Data out;
    encoder_gait::Input left{}, right{};
    unsigned now, allow;
    if (scanf("%f", &params.dofc_gain) != 1) return 1;
    #ifdef ENCODER_REPLAY_BENCH
    params.max_torque_nm = 0.5f;
    puts("us,g_l,g_r,d_ok,d_warm,tau,control_l,control_r,cycles_l,cycles_r,gate");
    #else
    puts("us,g_l,g_r,d_ok,d_warm,tau,control_l,control_r,cycles_l,cycles_r");
    #endif
    while (scanf("%u %u", &now, &allow) == 2) {
        if (!read_sample(left) || !read_sample(right)) return 2;
        engine.update(left, right, true, true, params, params, allow != 0, now, out);
        printf("%u,%u,%u,%u,%u,%.7f,", now, unsigned(out.left.valid), unsigned(out.right.valid),
               unsigned(out.dofc.valid), unsigned(out.dofc.warmed_up), out.dofc.left_torque);
        #ifdef ENCODER_REPLAY_V2
        printf("%u,%u,%u,%u", unsigned(out.left.control_valid), unsigned(out.right.control_valid),
               unsigned(out.left.cycles), unsigned(out.right.cycles));
        #ifdef ENCODER_REPLAY_BENCH
        printf(",%.6f", out.dofc.gate);
        #endif
        putchar('\n');
        #else
        puts(",,,");
        #endif
    }
    return 0;
}
