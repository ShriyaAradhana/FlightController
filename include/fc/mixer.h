#pragma once

#include <array>

namespace fc {

//  ControlEffort: what we want.
struct ControlEffort {
    double thrust = 0.0;  
    double roll = 0.0;   
    double pitch = 0.0; 
    double yaw = 0.0;   
};

//  MotorOutputs: what the motors fet.
using MotorOutputs = std::array<double, 4>;

// physical consts.
struct MixerParams {
    double rpLeverArm = 0.159;  //roll/pitch lever arm: drone arm 0.225 m * 0.707
    double yawTorquePerThrust = 0.016;  // yaw twist per N of thrust
    double singleMaxF = 7.85;  // ~800 g, estimate
    double idleF = 0.0;      // lowest command while flying
};

class Mixer {
public:
    explicit Mixer(MixerParams params = {});

    MotorOutputs mix(const ControlEffort& effort) const;

    const MixerParams& params() const { return params_; }

private:
    MixerParams params_;
};

} // namespace fc
