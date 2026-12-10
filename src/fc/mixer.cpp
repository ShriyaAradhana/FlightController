#include "fc/mixer.h"
//https://hoverbear.org/blog/quadcopters-yaw/
#include <algorithm>   // std::clamp, std::min_element, std::max_element
#include <cmath>       // std::isfinite

namespace fc {

namespace {

using Four = std::array<double, 4>;
constexpr std::array<std::array<double, 3>, 4> kSigns{{
    {{+1.0, +1.0, +1.0}},   // M0
    {{-1.0, +1.0, -1.0}},   // M1
    {{-1.0, -1.0, +1.0}},   // M2
    {{+1.0, -1.0, -1.0}},   // M3
}};

double spread(const Four& v) {
    const double biggest  = *std::max_element(v.begin(), v.end());
    const double smallest = *std::min_element(v.begin(), v.end());
    return biggest - smallest;
}

constexpr int kRoll = 0;
constexpr int kPitch = 1;
constexpr int kYaw = 2;
}


Mixer::Mixer(MixerParams params) : params_(params) {}

MotorOutputs Mixer::mix(const ControlEffort& crtlEffort) const {
    const MixerParams& p = params_;

    const double combinedMaxF = 4.0 * p.singleMaxF;
    //command_i = thrust_i / singleMaxF
    const double base  = crtlEffort.thrust / combinedMaxF;
    const double roll  = crtlEffort.roll / (p.rpLeverArm * combinedMaxF);
    const double pitch = crtlEffort.pitch / (p.rpLeverArm * combinedMaxF);
    const double yaw   = crtlEffort.yaw / (p.yawTorquePerThrust * combinedMaxF);

    Four roll_pitch{};
    Four yaw_part{};
    for (int i = 0; i < 4; ++i) {
        roll_pitch[i] = kSigns[i][kRoll]  * roll
                      + kSigns[i][kPitch] * pitch;
        yaw_part[i]   = kSigns[i][kYaw]   * yaw;
    }
    
    //yaw < thrust < roll pitch.
    const double room = 1.0 - p.idleF;

    if (spread(roll_pitch) > room) {
        const double s = room / spread(roll_pitch);   // a number below 1
        for (double& v : roll_pitch) v *= s;
    }
    double k = 1.0;
    while (k > 0.0) {
        Four test{};
        for (int i = 0; i < 4; ++i) test[i] = roll_pitch[i] + k * yaw_part[i];
        if (spread(test) <= room)
            break; 
        k -= 0.05;
    }
    if (k < 0.0) k = 0.0;


    // SHIFT ALL FOUR TOGETHER TO FIT
    MotorOutputs out{};
    for (int i = 0; i < 4; ++i) out[i] = base + roll_pitch[i] + k * yaw_part[i];
    //
    const double hi = *std::max_element(out.begin(), out.end());
    const double lo = *std::min_element(out.begin(), out.end());
    //
    double shift = 0.0;
    if (hi > 1.0)
        shift = 1.0 - hi;       // too high: slide down
    else if (lo < p.idleF)
        shift = p.idleF - lo;   // too low: slide up
    //
    for (double& v : out) v += shift;

    for (double& v : out) {
        if (std::isfinite(v) == false) v = 0.0;
        v = std::clamp(v, 0.0, 1.0);
    }
    return out;
}

} // namespace fc
