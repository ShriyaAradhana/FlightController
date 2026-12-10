#pragma once

#include "fc/math.h"

namespace fc {

struct IMUSample {
    Vec3 gyro{}; 
    Vec3 accel{};  //(0, 0, -9.81)
};

struct EstimatorParams {
    //How slowly the accelerometer corrects the gyro.
    double filterTimeConst = 0.5;
    double wakeUpTime = 1.0;
    double accel_tolerance = 0.5;
};


class AngleEstimator {
public:
    explicit AngleEstimator(EstimatorParams params = {});

    void update(const IMUSample& sample, double dt);

    // Best guess of rpy.
    EulerAngles angle() const { return angle_; }

    // latest bias corrected gyro.
    Vec3 angularRates() const { return angularRates_; }

    Vec3 gyroBias() const { return gyroBias_; }

    // False until calibration's finished.
    bool ready() const { return ready_; }

    void reset();

    // Roll and pitch implied by 1 accelerometer reading (yaw always 0).
    static EulerAngles tiltFromAccel(const Vec3& accel);

private:
    EstimatorParams params_;

    EulerAngles angle_{};   // current best guess
    Vec3 angularRates_{};   
    Vec3 gyroBias_{};

    // Calibration sticky notes.
    Vec3 gyro_sum_{};
    Vec3 accel_sum_{};
    int calibration_samples_ = 0;
    double calibration_elapsed_ = 0.0;
    bool ready_ = false;
};

} // namespace fc
