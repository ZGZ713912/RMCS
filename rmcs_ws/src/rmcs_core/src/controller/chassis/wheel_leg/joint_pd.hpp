#pragma once

namespace rmcs_core::controller::chassis::wheel_leg {

inline double
    joint_pd_torque(double target, double position, double velocity, double kp, double kd) {
    return kp * (target - position) - kd * velocity;
}

} // namespace rmcs_core::controller::chassis::wheel_leg
