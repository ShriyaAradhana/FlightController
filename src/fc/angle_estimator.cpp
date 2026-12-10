#include "fc/angle_estimator.h"
#include <cmath>

namespace fc {

AngleEstimator::AngleEstimator(EstimatorParams params) : params_(params) {}

// EulerAngles. Forumlae: {roll = std::atan2(-a.y, -a.z);, pitch = std::atan2( a.x, std::sqrt(a.y * a.y + a.z * a.z));,yaw = 0.0}.
//   a.x =  9.81 * sin(pitch)
//   a.y = -9.81 * sin(roll) * cos(pitch)
//   a.z = -9.81 * cos(roll) * cos(pitch)
EulerAngles AngleEstimator::tiltFromAccel(const Vec3& a) {
    const double roll  = std::atan2(-a.y, -a.z);
    const double pitch = std::atan2( a.x, std::sqrt(a.y * a.y + a.z * a.z));
    return {roll, pitch, 0.0};
}

void AngleEstimator::update(const IMUSample& s, double dt) {
    if (!(dt > 0.0) || !isFinite(s.gyro) || !isFinite(s.accel))
        return;

    if (ready_ == false) {
        gyro_sum_  = gyro_sum_  + s.gyro;
        accel_sum_ = accel_sum_ + s.accel;
        calibration_samples_ += 1;
        calibration_elapsed_ += dt;
        
        angle_ = tiltFromAccel(s.accel);
        //guess, check if finished
        if (calibration_elapsed_ >= params_.wakeUpTime) {
            const double n = static_cast<double>(calibration_samples_);
            gyroBias_   = gyro_sum_ / n;   
            angle_  = tiltFromAccel(accel_sum_ / n);    // average accel = start tilt  
            ready_  = true;
        }
        return;
    }
   
    angularRates_ = s.gyro - gyroBias_;
     // new angle = old angle + (how fast it changing) * (time).
    const EulerAngles d = eulerRates(angle_, angularRates_);
    angle_.roll  = angle_.roll  + d.roll  * dt;
    angle_.pitch = angle_.pitch + d.pitch * dt;
    angle_.yaw   = wrapPi(angle_.yaw + d.yaw * dt);

    double g_now = norm(s.accel);
    const double lo = (1.0 - params_.accel_tolerance) * kGravity;
    const double hi = (1.0 + params_.accel_tolerance) * kGravity;
    bool accel_ok = (g_now > lo) && (g_now < hi);
    
    if (accel_ok) {
    const EulerAngles acc = tiltFromAccel(s.accel);
    const double alpha = params_.filterTimeConst / (params_.filterTimeConst + dt);   // 0.998
    angle_.roll  = alpha * angle_.roll  + (1.0 - alpha) * acc.roll;
    angle_.pitch = alpha * angle_.pitch + (1.0 - alpha) * acc.pitch;
    }

}

void AngleEstimator::reset() {
    angle_ = {};
    angularRates_ = {};
    gyroBias_ = {};
    gyro_sum_ = {};
    accel_sum_ = {};
    calibration_samples_ = {};
    calibration_elapsed_ = {};
    ready_ = false;
    
}

} // namespace fc
