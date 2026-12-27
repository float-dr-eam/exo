// 一行对应同一轮打印的双髋快照。所有版本按时间顺序读入，互不共享周期或峰值历史。
#include "AnglePhase.h"
#include <cstdio>

int main() {
    encoder_gait::EncoderGaitEstimator old;
    AnglePhase angle, no_sign, clock_only, single, strong, asymmetric;
    unsigned now, seq, epoch, received, good, allowed;
    PeerMotion peer;
    unsigned peer_epoch, peer_t, peer_ok;
    float position, velocity, peer_q;
    while (std::scanf("%u %u %u %u %u %u %f %f %u %u %u %f",&now,&seq,&epoch,&received,&good,
                      &allowed,&position,&velocity,&peer_epoch,&peer_t,&peer_ok,&peer_q)==12) {
        const bool peer_moving=peer.update(now,peer_epoch,peer_t,allowed && peer_ok,peer_q);
        const encoder_gait::Input s{position,velocity,seq,epoch,received,good!=0};
        old.update(s,now,allowed!=0);
        const auto& g=old.output();
        std::printf("%d %.7f %.7f %u", g.control_valid,g.control_phase_rad,g.frequency_hz,g.cycles);
        const AnglePhase::Output versions[] = {
            angle.update(s,now,allowed!=0,peer_moving),
            no_sign.update(s,now,allowed!=0,peer_moving,false),
            clock_only.update(s,now,allowed!=0,peer_moving,true,0.f),
            single.update(s,now,allowed!=0,false),
            strong.update(s,now,allowed!=0,peer_moving,true,4.5f),
            asymmetric.update(s,now,allowed!=0,peer_moving,true,1.5f,true)
        };
        for (const auto& o : versions)
            std::printf(" %d %.7f %.7f %u",o.valid,o.phase,o.hz,o.cycles);
        std::printf(" %d\n", int(angle.reason()));
    }
}
