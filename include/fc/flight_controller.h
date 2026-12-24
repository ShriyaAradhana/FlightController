#pragma once

#include "fc/angle_estimator.h"
#include "fc/mixer.h"
#include "fc/pid.h"

namespace fc {
// where am i/is it armed/diff the target/how much torque/mixer tells motors.
struct PilotCommand {
    EulerAngles targetAngles{};// angle pilot wants drone to reach 
    double yawRate = 0.0;

    // Total thrust of all four motors, 1.1 kg * 9.81 = 10.8 N.
    double thrust = 0.0;
    
    //  true = motors live.
    bool arm = false;
};

enum class FlightState { Disarmed, Armed, Failsafe };
// Cascaded PID Control Loop 
//  Guessed numbers. Tune in sim @aradhana.
struct ControllerParams {
    // OUTER loop: (rad/s of target rate) per (rad of angle error).
    double kpAngle = 4.0; // kpangle is the proportional gain for the angle error. (how quickly to rotate) example. if angle error is 6 degrees, then rate of rotation is 6 * 4 = 24 degrees per second 
    double maxAngularRate = 3.0; // limit how much the outer loop can execute

    // INNER loop gains. rate PIDs.
    PIDGains rollRateGains{.kp = 0.22, .ki = 0.11, .kd = 0.0,
                             .maxOutput = 1.5, .maxIntegral = 5.0,
                             .dFilterTimeConst = 0.01};
    PIDGains pitchRateGains{.kp = 0.22, .ki = 0.11, .kd = 0.0,
                              .maxOutput = 1.5, .maxIntegral = 5.0,
                              .dFilterTimeConst = 0.01};
    PIDGains yawRateGains{.kp = 0.21, .ki = 0.10, .kd = 0.0,
                            .maxOutput = 0.15, .maxIntegral = 5.0,
                            .dFilterTimeConst = 0.0};

    double maxArmThrust = 0.5; // safety thresholds to not jump when already high
    double maxArmTilt = 0.2;// meant to arm when drone is fairly level
    double failsafeTilt = 1.0;// unsafe tilt after operation has started

    MixerParams mixer{};
    EstimatorParams estimator{};
};


class FlightController {// coordinator - update function- takes imu data and gives motor output. reset and status functions (has angle estimator, PIDs, mixre flight state)  
public:
    explicit FlightController(ControllerParams params = {});

    MotorOutputs update(const IMUSample& imu, const PilotCommand& command, double dt);

    void reset();

    // Read-only, for tests @aradhana.
    EulerAngles angle() const { return estimator_.angle(); }
    FlightState state() const { return state_; }
    Vec3 rate_setpoint() const { return rate_setpoint_; } // outer loop output
    ControlEffort last_effort() const { return last_effort_; } // inner loop output

private:
    void reset_pids();

    ControllerParams params_;

    AngleEstimator estimator_;

    PID roll_pid_;
    PID pitch_pid_;
    PID yaw_pid_;

    Mixer mixer_;

    FlightState state_ = FlightState::Disarmed;

    Vec3 rate_setpoint_{};  // what the outer loop.
    ControlEffort last_effort_{};
    MotorOutputs prevOutput_{};
};

} // namespace fc
