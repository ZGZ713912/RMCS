#pragma once

#include <algorithm>
#include <cmath>

namespace rmcs_core::hardware::evk {

class SpeedLoop {
public:
    void reset() { integral_ = 0; }

    double update(double target, double velocity, double dt, double kp, double ki, double limit) {
        if (!std::isfinite(velocity) || dt <= 0 || dt > .01) {
            reset();
            return 0;
        }
        const double error = target - velocity;
        const double proposed = std::clamp(integral_ + error * ki * dt, -limit, limit);
        const double raw = kp * error + proposed;
        if (std::abs(raw) <= limit || error * raw < 0)
            integral_ = proposed;
        return std::clamp(kp * error + integral_, -limit, limit);
    }

private:
    double integral_ = 0;
};

} // namespace rmcs_core::hardware::evk
