#include "fc/pid.h"
#include <algorithm>
#include <cmath>

namespace fc {

PID::PID(PIDGains gains) : gains_(gains) {}

double PID::update(double setpoint, double measurement, double dt) {

    if (!std::isfinite(dt) || dt <= 0.0 || !std::isfinite(setpoint) || !std::isfinite(measurement)) {
        return prevOutput_;
    }
    const double error = setpoint - measurement;    // Negative error's too hgih.

    // P
    double finalP =  gains_.kp * error;

    // I
    double new_area = error * dt;
    double integral_candidate = std::clamp(integral_ + new_area, -gains_.maxIntegral, gains_.maxIntegral);
    double finalI = gains_.ki * integral_candidate;


    // D, https://hackaday.com/2026/08/06/calculus-free-pid-almost-in-a-spreadsheet/
    double finalD = 0.0;
    if (!isFirstSample_) {
            const double d_raw = -(measurement - prevMeasurement_) / dt;
            const double alpha = dt / (gains_.dFilterTimeConst + dt);
            smoothedDerivative_ = (1.0 - alpha) * smoothedDerivative_ + alpha * d_raw;
            finalD = gains_.kd * smoothedDerivative_;
        }

    double unclamped_output =  finalP + finalI + finalD;


    double clamped_output = std::clamp(
        unclamped_output,
        -gains_.maxOutput,
        gains_.maxOutput
    );
    const bool outputMaxed = (clamped_output != unclamped_output);
    const bool ErrorDrivesMaxed = ((unclamped_output > 0.0) == (error > 0.0));


    if (outputMaxed && ErrorDrivesMaxed) {
    }
    else {
        integral_ = integral_candidate;
    }

    isFirstSample_ = false;
    prevMeasurement_ = measurement;
    prevOutput_ = clamped_output;
    return clamped_output;
}

void PID::reset() {
    integral_ = 0.0;
    prevMeasurement_ = 0.0;
    smoothedDerivative_ = 0.0;
    prevOutput_ = 0.0;
    isFirstSample_ = true;
}

} // namespace fc

// https://docs.duckietown.com/ente/course-intro-to-drones/pid-controllers/theory/pid-generalities.html
// https://www.youtube.com/watch?v=4dg_s4zlm9U
// https://www.youtube.com/playlist?list=PLeuMA6tJBPKvqIveRYTqwBjjXLblVpeoh
// https://mtsuav.com/open-source-software/pid-controller-drones-ardupilot-mission-planner-tuning/

