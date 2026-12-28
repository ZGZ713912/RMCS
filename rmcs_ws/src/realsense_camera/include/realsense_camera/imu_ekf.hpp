#pragma once

#include <algorithm>
#include <cmath>

#include <eigen3/Eigen/Geometry>

namespace realsense_camera {

// Self-contained quaternion attitude filter (200 Hz gyro integration + online stationary
// gyro-bias tracking + gated gravity tilt alignment), decoupled from rmcs_core internals.
class AttitudeFilter {
public:
    struct Config {
        double accel_kp = 2.4;                  // Gravity tilt alignment gain [rad/s].
        double accel_gate_min_g = 0.80;         // Reject linear shocks outside [0.8g, 1.2g].
        double accel_gate_max_g = 1.20;
        double stationary_gyro_thresh = 0.06;   // [rad/s] below which gyro bias adapts.
        double stationary_accel_tol_g = 0.08;   // |norm(a)/g - 1| threshold for stationary.
        double gyro_bias_alpha = 0.015;         // Per-sample EMA gain when stationary.
        double max_gyro_bias_rad_s = 0.15;      // Clamp bias against corruption.
    };

    AttitudeFilter() = default;
    explicit AttitudeFilter(Config config)
        : config_(config) {}

    void reset() noexcept {
        q_ = Eigen::Quaterniond::Identity();
        gyro_bias_.setZero();
        initialized_ = false;
        stationary_ = false;
    }

    [[nodiscard]] bool initialized() const noexcept { return initialized_; }
    [[nodiscard]] bool stationary() const noexcept { return stationary_; }
    [[nodiscard]] Eigen::Quaterniond quaternion() const noexcept { return q_; }
    [[nodiscard]] Eigen::Vector3d gyro_bias() const noexcept { return gyro_bias_; }

    // Camera-link gravity vector (unit vector pointing straight DOWN in camera_link).
    [[nodiscard]] Eigen::Vector3d gravity_in_camera() const noexcept {
        return q_.conjugate() * (-Eigen::Vector3d::UnitZ());
    }

    bool reset_from_accel(const Eigen::Vector3d& accel_mps2) noexcept {
        const double norm = accel_mps2.norm();
        if (!accel_mps2.allFinite() || norm < 1e-3)
            return false;
        // Specific force measured in sensor frame when stationary equals R^T * UnitZ (world UP).
        const Eigen::Vector3d up_cam = accel_mps2 / norm;
        const double gx = up_cam.x();
        const double gy = up_cam.y();
        const double gz = std::clamp(up_cam.z(), -1.0, 1.0);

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

        const double accel_g = accel_mps2.norm() / 9.80665;
        const Eigen::Vector3d gyro_unbiased = gyro_rad_s - gyro_bias_;

        // Detect quasi-stationary intervals to slowly adapt gyro bias and eliminate yaw drift.
        stationary_ = gyro_unbiased.norm() < config_.stationary_gyro_thresh
                   && std::abs(accel_g - 1.0) < config_.stationary_accel_tol_g;
        if (stationary_) {
            gyro_bias_ += config_.gyro_bias_alpha * (gyro_rad_s - gyro_bias_);
            for (int i = 0; i < 3; ++i) {
                gyro_bias_[i] =
                    std::clamp(gyro_bias_[i], -config_.max_gyro_bias_rad_s, config_.max_gyro_bias_rad_s);
            }
        }

        Eigen::Vector3d omega = gyro_rad_s - gyro_bias_;
        if (stationary_ && omega.norm() < 0.008)
            omega.setZero();

        if (accel_g >= config_.accel_gate_min_g && accel_g <= config_.accel_gate_max_g) {
            const Eigen::Vector3d meas_up = accel_mps2.normalized();
            const Eigen::Vector3d pred_up = q_.conjugate() * Eigen::Vector3d::UnitZ();
            const Eigen::Vector3d err = meas_up.cross(pred_up);
            // Apply tilt correction strictly orthogonal to world up so gravity never corrupts yaw.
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
    Eigen::Vector3d gyro_bias_ = Eigen::Vector3d::Zero();
    bool initialized_ = false;
    bool stationary_ = false;
};

} // namespace realsense_camera
