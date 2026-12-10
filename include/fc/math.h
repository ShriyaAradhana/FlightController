#pragma once
#include <cmath>

namespace fc {
    
inline constexpr double kGravity = 9.81;
inline constexpr double kPi = 3.14159265358979323846;

//  Vec3, gyro readings (p, q, r), drone pov, gyro bias.
struct Vec3 {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
};

// EulerAngles: how tilted the drone is relative to the world.
struct EulerAngles {
    double roll = 0.0;
    double pitch = 0.0;
    double yaw = 0.0;
};

//  add up gyro readings during calibration.
constexpr Vec3 operator+(const Vec3& a, const Vec3& b) {
    return {a.x + b.x, a.y + b.y, a.z + b.z};
}

// Remove the gyro bias:  corrected = raw - bias.
constexpr Vec3 operator-(const Vec3& a, const Vec3& b) {
    return {a.x - b.x, a.y - b.y, a.z - b.z};
}

constexpr Vec3 operator*(double s, const Vec3& v) {
    return {s*v.x, s*v.y, s*v.z};
}

// avg. readings.
constexpr Vec3 operator/(const Vec3& v, double s) {
    return {v.x/s, v.y/s, v.z/s};
}

// magnitude.
inline double norm(const Vec3& v) {
    return std::sqrt(v.x*v.x + v.y*v.y + v.z*v.z);
}

// Pas NaN.
inline bool isFinite(const Vec3& v) {
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

inline bool isFinite(const EulerAngles& a) {
    return std::isfinite(a.roll) && std::isfinite(a.pitch) && std::isfinite(a.yaw);
}

inline double wrapPi(double a) {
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
