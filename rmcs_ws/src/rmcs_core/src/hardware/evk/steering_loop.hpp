#pragma once

#include <algorithm>
#include <cmath>

#include "hardware/evk/speed_loop.hpp"

namespace rmcs_core::hardware::evk {

class SteeringLoop {
public:
    void reset() { velocity_loop_.reset(); }

    double update(
        double target_angle, double angle, double velocity, double dt, double angle_kp,
        double velocity_kp, double velocity_ki, double velocity_limit, double current_limit) {
        if (!std::isfinite(target_angle) || !std::isfinite(angle)) {
            reset();
            return 0;
        }
        const double target_velocity =
            std::clamp(angle_kp * (target_angle - angle), -velocity_limit, velocity_limit);
        // SteeringWheelController produces Nm; GM6020 torque constant is 0.741 Nm/A.
        return velocity_loop_.update(
                   target_velocity, velocity, dt, velocity_kp, velocity_ki, current_limit * .741)
             / .741;
    }

private:
    SpeedLoop velocity_loop_;
};

} // namespace rmcs_core::hardware::evk
