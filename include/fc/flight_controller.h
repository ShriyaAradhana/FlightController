#pragma once

#include "fc/angle_estimator.h"
#include "fc/mixer.h"
#include "fc/pid.h"

namespace fc {
// where am i/is it armed/diff the target/how much torque/mixer tells motors.
struct PilotCommand {
    EulerAngles targetAngles{};
    double yawRate = 0.0;

    // Total thrust of all four motors, 1.1 kg * 9.81 = 10.8 N.
    double thrust = 0.0;
    
    //  true = motors live.
    bool arm = false;
};

enum class FlightState { Disarmed, Armed, Failsafe };

//  Guessed numbers. Tune in sim @aradhana.
struct ControllerParams {
    // OUTER loop: (rad/s of target rate) per (rad of angle error).
    double maxDt = 0.010; //max accepted time step in seconds. 
    double kpAngle = 4.0;
    double maxAngularRate = 3.0;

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

    double maxArmThrust = 0.5;
    double maxArmTilt = 0.2;
    double failsafeTilt = 1.0;

    MixerParams mixer{};
    EstimatorParams estimator{};
};


class FlightController {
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
