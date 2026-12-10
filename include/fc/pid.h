#pragma once

namespace fc {

struct PIDGains {

    double kp = 0.0;
    double ki = 0.0;
    double kd = 0.0;
        
    double maxOutput = 1e9;

    // MAXIMUM ACCUMULATED ERROR
    double maxIntegral = 1e9;

    // DERIVATIVE FILTER TIME CONSTANT
    double dFilterTimeConst = 0.0;
};


class PID {
public:

    explicit PID(PIDGains gains = {});

    double update(double setpoint,
                  double measurement,
                  double dt);

    void reset();

    double integral() const {
        return integral_;
    }

    const PIDGains& gains() const {
        return gains_;
    }

private:
    PIDGains gains_;

    // error * dt
    double integral_ = 0.0;

    double prevMeasurement_ = 0.0;

    double smoothedDerivative_ = 0.0;

    double prevOutput_ = 0.0;

    bool isFirstSample_ = true;
};

} // namespace fc
