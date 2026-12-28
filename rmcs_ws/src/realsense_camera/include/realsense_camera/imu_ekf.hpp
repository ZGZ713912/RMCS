#pragma once

#include <algorithm>
#include <cmath>

#include <eigen3/Eigen/Geometry>

namespace realsense_camera {

// Self-contained quaternion attitude filter (gyro integration + gated gravity correction)
// keeping realsense_camera completely decoupled from rmcs_core internals.
class AttitudeFilter {
public:
    struct Config {
        double accel_kp = 1.8;          // Gravity alignment gain [rad/s].
        double accel_gate_min_g = 0.75; // Reject strong linear acceleration / shocks.
        double accel_gate_max_g = 1.25;
    };

    AttitudeFilter() = default;
    explicit AttitudeFilter(Config config)
        : config_(config) {}

    void reset() noexcept {
        q_ = Eigen::Quaterniond::Identity();
        initialized_ = false;
    }

    [[nodiscard]] bool initialized() const noexcept { return initialized_; }

    [[nodiscard]] Eigen::Quaterniond quaternion() const noexcept { return q_; }

    bool reset_from_accel(const Eigen::Vector3d& accel_mps2) noexcept {
        const double norm = accel_mps2.norm();
        if (!accel_mps2.allFinite() || norm < 1e-3)
            return false;
        // Specific force measured in sensor frame when stationary equals R^T * UnitZ.
        const Eigen::Vector3d g_meas = accel_mps2 / norm;
        const double gx = g_meas.x();
        const double gy = g_meas.y();
        const double gz = std::clamp(g_meas.z(), -1.0, 1.0);

        if (gz >= 0.0) {
            const double s = std::sqrt(0.5 * (1.0 + gz));
            const double inv = 0.5 / s;
            q_ = Eigen::Quaterniond(s, gy * inv, -gx * inv, 0.0).normalized();
        } else {
            const double s = std::sqrt(0.5 * (1.0 - gz));
            const double inv = 0.5 / s;
            q_ = Eigen::Quaterniond(gy * inv, s, 0.0, gx * inv).normalized();
        }
        initialized_ = true;
        return true;
    }

    bool update(
        const Eigen::Vector3d& gyro_rad_s, const Eigen::Vector3d& accel_mps2,
        double dt_s) noexcept {
        if (!gyro_rad_s.allFinite() || !accel_mps2.allFinite() || !std::isfinite(dt_s)
            || dt_s <= 0.0 || dt_s > 0.25) {
            return false;
        }
        if (!initialized_)
            return reset_from_accel(accel_mps2);

        Eigen::Vector3d omega = gyro_rad_s;
        const double accel_g = accel_mps2.norm() / 9.80665;
        if (accel_g >= config_.accel_gate_min_g && accel_g <= config_.accel_gate_max_g) {
            const Eigen::Vector3d meas_up = accel_mps2.normalized();
            const Eigen::Vector3d pred_up = q_.conjugate() * Eigen::Vector3d::UnitZ();
            const Eigen::Vector3d err = meas_up.cross(pred_up);
            // Only apply tilt correction orthogonal to world up (do not corrupt yaw).
            const Eigen::Vector3d tilt_corr = err - pred_up * pred_up.dot(err);
            omega += config_.accel_kp * tilt_corr;
        }

        const double angle = omega.norm() * dt_s;
        if (angle > 1e-12) {
            const Eigen::Quaterniond dq(Eigen::AngleAxisd(angle, omega.normalized()));
            q_ = (q_ * dq).normalized();
        }
        return true;
    }

private:
    Config config_{};
    Eigen::Quaterniond q_ = Eigen::Quaterniond::Identity();
    bool initialized_ = false;
};

} // namespace realsense_camera
