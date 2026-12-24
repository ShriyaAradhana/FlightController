/* The angle estimator uses the drone's gyroscope and accelerometer to estimate its roll, pitch and yaw. During the first 
second after startup, it assumes the drone is still. It averages the gyro readings to learn each axis's offset and uses the accelerometer to estimate the starting rol and pitch. After calibration, it subtracts those offsets from each new gyro reading and uses the elapsed time to calculate how much the drone has turned. 
    When the accelerometer reading is close enough to 1g, the code uses it to gradually correct roll and pitch. Yaw is tracked from the gyro alone because gravity gives no information 
about heading. The flight controller then uses the estimated angles and rotation rates to decide how to move the drone toward the pilot's command. (explain 1g usage) */ 
#pragma once

#include "fc/math.h"

namespace fc {

struct IMUSample {// one set of measurements from the drone's motion sensor
    Vec3 gyro{}; // how fast the drone is rotation about each of its axis
    Vec3 accel{};  //(0, 0, -9.81)// specific force on each axis (a level drone on a table reads about 0,0, -9.8) 
};

struct EstimatorParams {
    //How slowly the accelerometer corrects the gyro.
    double filterTimeConst = 0.5;// controls how gradually, the accelerator corrects the tilt estimate. 
    double wakeUpTime = 1.0;// The estimator spends its first second calibrating
    double accel_tolerance = 0.5;// allows tilt correction when acceleration magnitude wihtin 50% of 1g.  
};

// angle estimator answers one question: how is the drone tilted right now
class AngleEstimator {
public:
    explicit AngleEstimator(EstimatorParams params = {});

    void update(const IMUSample& sample, double dt);// process the latest sensor readings and elapsed time

    // Best guess of rpy.
    EulerAngles angle() const { return angle_; }// store the accumulated estimate of roll, pitch, and yaw

    // latest bias corrected gyro.
    Vec3 angularRates() const { return angularRates_; }// store how fast the drone is turning after bias correction. 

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
    Vec3 gyroBias_{};// remember how much each gyro axis reads when actual rotation is zero ??

    // Calibration sticky notes.
    Vec3 gyro_sum_{};// add up gyro readings while drone is expected to be still
    Vec3 accel_sum_{};// add up accelerometer readings to estimate the starting tilt
    int calibration_samples_ = 0;// count the readings so the estimator can calculate their average
    double calibration_elapsed_ = 0.0;// track how many seconds of caliabration have elapsed 
    bool ready_ = false;// becomes true when start up calibration finishes
};


} // namespace fc
