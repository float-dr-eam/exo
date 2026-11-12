// Offline educational replay of measured hip angles through production DOFC.
// No Arduino / motor interface. This deliberately uses anatomical standing zero,
// unlike the firmware's currently arbitrary epoch-relative Pr.
#include "../../src/src/EncoderDofc.h"
#include "../../src/src/EncoderGaitEstimator.h"
#include <fstream>
#include <sstream>
#include <string>
#include <iomanip>
#include <cassert>
#include <cmath>

int main(int argc, char** argv) {
    if (argc != 3) return 2;
    std::ifstream in(argv[1]); std::ofstream out(argv[2]);
    if (!in || !out) return 3;
    encoder_dofc::Baseline dofc[3];
    const uint32_t delays[] = {0, 100000, 250000};
    for (unsigned j=0; j<3; ++j) {
        encoder_dofc::Config c; c.gain=.5f; c.delay_us=delays[j];
        assert(dofc[j].configure(c));
    }
    encoder_gait::EncoderGaitEstimator gait;
    std::string line; std::getline(in,line);
    const std::string expected="time_s,l_hip_angle_deg,l_hip_vel_deg_s,l_hip_moment_nm_kg,r_hip_angle_deg,r_hip_vel_deg_s,r_hip_moment_nm_kg,";
    if (line.compare(0,expected.size(),expected)!=0) return 5;
    out << "time_s,u0_nm,u100_nm,u250_nm,g_phase_rad,g_valid\n" << std::setprecision(9);
    uint32_t seq=0;
    while(std::getline(in,line)) {
        std::istringstream row(line); std::string cell; double a[7];
        for (unsigned j=0;j<7;++j) { if(!std::getline(row,cell,',')) return 4; a[j]=std::stod(cell); }
        const float rad=3.14159265358979323846f/180.0f;
        const uint32_t now=1000000u+uint32_t(std::llround(a[0]*1e6));
        encoder_dofc::Sample l,r;
        l.position=float(a[1])*rad; l.velocity=float(a[2])*rad;
        r.position=float(a[4])*rad; r.velocity=float(a[5])*rad;
        l.received_us=r.received_us=now; l.sequence=r.sequence=++seq;
        l.epoch=r.epoch=1; l.valid=r.valid=true;
        out << a[0];
        for (unsigned j=0;j<3;++j) {
            const auto result=dofc[j].update(l,r,now);
            assert(std::isfinite(result.left_torque));
            assert(std::abs(result.left_torque)<=1.00001f);
            out << ',' << result.left_torque;
        }
        encoder_gait::Input gi;
        gi.position=l.position; gi.velocity=l.velocity; gi.sequence=seq;
        gi.epoch=1; gi.received_us=now; gi.valid=true;
        gait.update(gi,now); const auto g=gait.output();
        out << ',' << g.phase_rad << ',' << unsigned(g.valid) << '\n';
    }
    return 0;
}
