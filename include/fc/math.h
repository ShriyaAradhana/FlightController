#pragma once
#include <cmath>
// math.h gives flight controller two ways to store three numbers and a set of functions for working with them.
// How to read the files in order? 

namespace fc {
    
inline constexpr double kGravity = 9.81;// acc due to g
inline constexpr double kPi = 3.14159265358979323846;// angle conversions 

//  Vec3, gyro readings (p, q, r), drone pov, gyro bias. define a type that holds three components of a vector. 
struct Vec3 {
// starting value
    double x = 0.0; // x forward
    double y = 0.0; // y right
    double z = 0.0;// z down
// Vec3 takes its units from whatever you put into it. For example, s.gyro uses rad/s, while s.accel uses m/s^2. C++ sees both as Vec3`
};

// EulerAngles: how tilted the drone is relative to the world. 
struct EulerAngles {
    double roll = 0.0; // roll angle in radians. positive roll lowers the right side
    double pitch = 0.0; // pitch angle in radians. positive roll raises the nose
    double yaw = 0.0; // yaw angle in radians. 
};
// a.x and b.x notation means x component of vector a and b respectively
//  add up gyro readings during calibration.
constexpr Vec3 operator+(const Vec3& a, const Vec3& b) {
    return {a.x + b.x, a.y + b.y, a.z + b.z};//  while calibrating  gyro_sum_+s.gyro accumulate readings
}

// Remove the gyro bias:  corrected = raw - bias.
constexpr Vec3 operator-(const Vec3& a, const Vec3& b) {
    return {a.x - b.x, a.y - b.y, a.z - b.z};
}
// multiplication of vector comp with scalar comp to scale the whole vector
constexpr Vec3 operator*(double s, const Vec3& v) {
    return {s*v.x, s*v.y, s*v.z};
}

// avg. readings. divides each component by s.gryo_sum_/n gives the average of n calibration samples.
constexpr Vec3 operator/(const Vec3& v, double s) {
    return {v.x/s, v.y/s, v.z/s};
}

// magnitude 
inline double norm(const Vec3& v) {
    return std::sqrt(v.x*v.x + v.y*v.y + v.z*v.z);
}

// Pas NaN.
inline bool isFinite(const Vec3& v) { // check the vector without changing it
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);// are the xyz components finite numbers
}

inline bool isFinite(const EulerAngles& a) { // checking if angle set is finite  
    
    return std::isfinite(a.roll) && std::isfinite(a.pitch) && std::isfinite(a.yaw);
}

inline double wrapPi(double a) {// keeps angle between -pi and -pi. 
    return std::remainder(a, 2.0 * kPi);
}

constexpr double degToRad(double deg) {
    return (deg * kPi / 180.0);
}
constexpr double radToDeg(double rad) {
    return rad * 180.0 / kPi;
}

inline EulerAngles eulerRates(const EulerAngles& ang, const Vec3& w) {
    double sr = std::sin(ang.roll);
    double cr = std::cos(ang.roll);
    double tp = std::tan(ang.pitch);
    double cp = std::cos(ang.pitch);

    double roll_rate = w.x + (w.y * sr + w.z * cr) * tp; // = p + (q * sin(roll) + r * cos(roll)) * tan(pitch)
    double pitch_rate = w.y * cr - w.z * sr; // = q * cos(roll) - r * sin(roll)
    double yawRate = (w.y * sr + w.z * cr) / cp; // = (q * sin(roll) + r * cos(roll)) / cos(pitch)

    return {roll_rate, pitch_rate, yawRate};
}

} // namespace fc
