#include "fc/flight_controller.h"

#include <algorithm>   // std::clamp, std::max
#include <cmath>       // std::abs, std::isfinite

namespace fc {

FlightController::FlightController(ControllerParams params)
    : params_(params), 
      estimator_(params.estimator),
      roll_pid_(params.rollRateGains),
      pitch_pid_(params.pitchRateGains),
      yaw_pid_(params.yawRateGains),
      mixer_(params.mixer) {}

MotorOutputs FlightController::update(const IMUSample& imu, const PilotCommand& cmd, double dt) {

    if (!cmd.arm) 
    {
        state_- FlightState::Disarmed; 
    }
    // Only valid timing and sensor readings may advance the estimator. 
    const bool timingValid = std::isfinite(dt) && dt > 0.0 && dt <= params_.maxDt;
    const book imuValid = isfinite(imu.gyro) && isFinite(imu.accel); 
    const book sampleValid = timingValid && imuValid; 

    if (sampleValid) 
    {
        estimator_,update(imu, dt); // still calibrates while the drone is disarmed. 
    }
    const EulerAngles ang = estimator_.angle(); 
    const Vec3 angularRates= estimator_.angularRates(); 
    const bool commandValid = 
 
    std::isfinite(cmd.thrust) && smd.thrust >= 0.0 && std::isfinite(cmd.targetAngles.roll) && std::isfinite(cmd.targetAngles.pitch) && std::isfinite(cmd.yawRate); 
    const bool sane = sampleValid && commandValid && isFinite(ang) && isFinite(angularRates); 
    
    // ang for the OUTER loop. angularRates for the INNER loop.
    
    const bool flat = std::abs(ang.roll)  < params_.maxArmTilt && std::abs(ang.pitch) < params_.maxArmTilt;
    const bool flipped = std::abs(ang.roll)  > params_.failsafeTilt || std::abs(ang.pitch) > params_.failsafeTilt;

    //STATE MACHINE
    switch (state_) {
        case FlightState::Disarmed:
            if (cmd.arm && estimator_.ready() && sane && flat && (cmd.thrust <= params_.maxArmThrust)){
                reset_pids(); //for I
                state_ = FlightState::Armed;
            }
            break;

        case FlightState::Armed:
            if (!cmd.arm) {
                state_ = FlightState::Disarmed;
                }
            else if (!sane || flipped) {
                state_ = FlightState::Failsafe;
            }
            break;

        case FlightState::Failsafe:
            if (!cmd.arm) {
                state_ = FlightState::Disarmed;
            }
            break;
        }

    //  NOT ARMED
    if (state_ != FlightState::Armed) {
        rate_setpoint_ = {};
        last_effort_   = {};
        prevOutput_   = {};     // all 4 motors = 0
        return prevOutput_;
    }

    // outer loop angle error -> how fast to spin
    const double r = params_.maxAngularRate;
    rate_setpoint_.x = std::clamp(params_.kpAngle * (cmd.targetAngles.roll - ang.roll), -r, r);
    rate_setpoint_.y = std::clamp(params_.kpAngle * (cmd.targetAngles.pitch - ang.pitch), -r, r);

    // yaw -- no outer loop, the pilot's yawRate IS the target
    rate_setpoint_.z = std::clamp(cmd.yawRate, -r, r);

    //inner loop -- spin rate error -> torque
    ControlEffort effort;
    effort.thrust = std::max(0.0, cmd.thrust);
    effort.roll   = roll_pid_.update(rate_setpoint_.x,  angularRates.x, dt);
    effort.pitch  = pitch_pid_.update(rate_setpoint_.y, angularRates.y, dt);
    effort.yaw    = yaw_pid_.update(rate_setpoint_.z,   angularRates.z, dt);
    last_effort_  = effort;

    // x <-> roll <-> p,  y <-> pitch <-> q, z <-> yaw <-> r.

    prevOutput_ = mixer_.mix(effort);
    return prevOutput_;
}

void FlightController::reset() {
    estimator_.reset();
    reset_pids();
    state_ = FlightState::Disarmed;
    last_effort_   = {};
    rate_setpoint_ = {};
    prevOutput_   = {};
}

void FlightController::reset_pids() {
    roll_pid_.reset();
    pitch_pid_.reset();
    yaw_pid_.reset();
}

} // namespace fc
