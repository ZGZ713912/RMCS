#pragma once

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <deque>
#include <mutex>
#include <optional>

#include <eigen3/Eigen/Geometry>
#include <rmcs_description/tf_description.hpp>
#include <rmcs_description/wheel_leg.hpp>

namespace rmcs_elevation_mapping::kernel {

struct GimbalExtrinsicsConfig {
    // BaseLink -> Gimbal yaw joint origin [m] (used when /tf has no GimbalCenterLink translation).
    Eigen::Vector3d gimbal_yaw_origin_m{0.0, 0.000871120294, 0.081496878158};
    // YawLink -> PitchLink joint offset [m].
    Eigen::Vector3d gimbal_pitch_offset_m{0.000288507117, 0.000441707624, 0.096998994296};
    // PitchLink -> Depth camera optical center [m].
    Eigen::Vector3d camera_in_pitch_m{0.109200492883, 0.042700172082, 0.030720127546};
    // Fallback mounting tilt in PitchLink [deg] when camera internal IMU is disabled/unavailable.
    double camera_pitch_down_deg = 27.0;
    double camera_roll_deg = 0.0;
    double camera_yaw_deg = 0.0;
    // Joint rotation axes when falling back to scalar joint angles without /tf.
    Eigen::Vector3d yaw_axis = Eigen::Vector3d::UnitZ();
    Eigen::Vector3d pitch_axis = Eigen::Vector3d::UnitY();
    double yaw_sign = 1.0;
    double pitch_sign = 1.0;
    // Nominal standing base height above support ground [m] (initial prior before FK/VIO updates).
    double nominal_base_height_m = 0.35;
    double wheel_radius_m = 0.06;
};

struct PoseSnapshot {
    using Clock = std::chrono::steady_clock;

    Clock::time_point timestamp{};
    Eigen::Vector3d odom_position = Eigen::Vector3d::Zero();
    double odom_yaw = 0.0;
    Eigen::Quaterniond body_orientation = Eigen::Quaterniond::Identity();
    // Depth camera's own internal IMU orientation (world <- camera_link) & integrated yaw.
    bool has_camera_imu = false;
    Eigen::Quaterniond camera_imu_orientation = Eigen::Quaterniond::Identity();
    double camera_imu_yaw = 0.0;
    // Optional direct BaseLink <- PitchLink transform extracted from RMCS /tf (fast_tf).
    bool has_tf_pitch_in_base = false;
    Eigen::Quaterniond pitch_in_base_rot = Eigen::Quaterniond::Identity();
    Eigen::Vector3d pitch_in_base_pos = Eigen::Vector3d::Zero();
    // Scalar gimbal joint angles (used for HUD/telemetry and fallback when /tf is unavailable).
    double gimbal_yaw = 0.0;
    double gimbal_pitch = 0.0;
    // Instantaneous wheel-leg FK chassis height above ground [m] when leg joints are ready.
    bool has_leg_height = false;
    double leg_height_m = 0.35;
    bool valid = false;
};

struct CameraPoseInOdom {
    Eigen::Matrix3d rotation_odom_from_optical = Eigen::Matrix3d::Identity();
    Eigen::Vector3d origin_odom = Eigen::Vector3d::Zero();
    double look_yaw_odom = 0.0;
    double look_pitch_down_rad = 0.0;
    double look_roll_rad = 0.0;
};

inline double wrap_angle_diff(double a, double b) {
    return std::atan2(std::sin(a - b), std::cos(a - b));
}

// Map RealSense optical frame (X right, Y down, Z forward) -> camera_link (X fwd, Y left, Z up).
inline Eigen::Matrix3d optical_to_camera_link_rotation() {
    Eigen::Matrix3d r;
    r << 0.0, 0.0, 1.0, -1.0, 0.0, 0.0, 0.0, -1.0, 0.0;
    return r;
}

// Leveled rotation (roll & pitch removed relative to gravity, zero yaw) from sensor-frame gravity.
// Maps sensor_link -> gravity-leveled frame whose +Z is world UP and +X is horizontal forward.
inline Eigen::Matrix3d leveled_rotation_from_gravity(const Eigen::Vector3d& gravity_in_sensor) {
    const double norm = gravity_in_sensor.norm();
    if (!gravity_in_sensor.allFinite() || norm < 1e-6)
        return Eigen::Matrix3d::Identity();
    const Eigen::Vector3d up = -gravity_in_sensor / norm;
    Eigen::Vector3d forward = Eigen::Vector3d::UnitX() - up * up.x();
    const double fwd_norm = forward.norm();
    if (fwd_norm < 1e-4) {
        // Near-vertical camera pitch (+/-90 deg): derive horizontal heading from -sign(up.x)*Z.
        const Eigen::Vector3d fallback_axis =
            up.x() >= 0.0 ? Eigen::Vector3d{0.0, 0.0, -1.0} : Eigen::Vector3d{0.0, 0.0, 1.0};
        forward = fallback_axis - up * up.dot(fallback_axis);
        const double fn2 = forward.norm();
        forward = fn2 > 1e-6 ? (forward / fn2) : Eigen::Vector3d::UnitY().cross(up).normalized();
    } else {
        forward /= fwd_norm;
    }
    const Eigen::Vector3d left = up.cross(forward).normalized();

    Eigen::Matrix3d r_leveled_from_sensor;
    r_leveled_from_sensor.row(0) = forward.transpose();
    r_leveled_from_sensor.row(1) = left.transpose();
    r_leveled_from_sensor.row(2) = up.transpose();
    return r_leveled_from_sensor;
}

inline Eigen::Matrix3d camera_mount_rotation_in_pitch(const GimbalExtrinsicsConfig& cfg) {
    constexpr double kDeg2Rad = 3.14159265358979323846 / 180.0;
    const Eigen::AngleAxisd r_yaw(cfg.camera_yaw_deg * kDeg2Rad, Eigen::Vector3d::UnitZ());
    const Eigen::AngleAxisd r_pitch(cfg.camera_pitch_down_deg * kDeg2Rad, Eigen::Vector3d::UnitY());
    const Eigen::AngleAxisd r_roll(cfg.camera_roll_deg * kDeg2Rad, Eigen::Vector3d::UnitX());
    return (r_yaw * r_pitch * r_roll).toRotationMatrix() * optical_to_camera_link_rotation();
}

// Extract BaseLink <- PitchLink transform directly from RMCS /tf using fast_tf::cast.
inline bool extract_pitch_in_base_from_tf(
    const rmcs_description::Tf& tf, Eigen::Quaterniond& rot_out, Eigen::Vector3d& pos_out) {
    using rmcs_description::BaseLink;
    using rmcs_description::PitchLink;

    const auto ex =
        fast_tf::cast<BaseLink>(PitchLink::DirectionVector{Eigen::Vector3d::UnitX()}, tf);
    const auto ey =
        fast_tf::cast<BaseLink>(PitchLink::DirectionVector{Eigen::Vector3d::UnitY()}, tf);
    const auto ez =
        fast_tf::cast<BaseLink>(PitchLink::DirectionVector{Eigen::Vector3d::UnitZ()}, tf);
    const auto org = fast_tf::cast<BaseLink>(PitchLink::Position{Eigen::Vector3d::Zero()}, tf);

    Eigen::Matrix3d r;
    r.col(0) = *ex;
    r.col(1) = *ey;
    r.col(2) = *ez;
    if (!r.allFinite() || !org->allFinite() || std::abs(r.determinant() - 1.0) > 0.05)
        return false;

    rot_out = Eigen::Quaterniond(r).normalized();
    pos_out = *org;
    return true;
}

// Compute gravity-leveled optical rotation R_leveled_from_optical (zero yaw, true roll & pitch).
// When use_camera_imu_attitude is enabled and the camera's internal IMU is valid, this directly
// reflects the camera's real shooting angle relative to gravity with zero mounting-angle error.
inline Eigen::Matrix3d compute_camera_leveled_from_optical(
    const PoseSnapshot& pose, const GimbalExtrinsicsConfig& cfg, bool use_camera_imu_attitude) {
    if (use_camera_imu_attitude && pose.has_camera_imu) {
        const Eigen::Vector3d g_cam =
            pose.camera_imu_orientation.conjugate() * (-Eigen::Vector3d::UnitZ());
        return leveled_rotation_from_gravity(g_cam) * optical_to_camera_link_rotation();
    }

    // Fallback: chassis gravity + gimbal pitch/TF + configured camera_pitch_down_deg.
    const Eigen::Vector3d g_body = pose.body_orientation.conjugate() * (-Eigen::Vector3d::UnitZ());
    const Eigen::Matrix3d r_lvl_from_body = leveled_rotation_from_gravity(g_body);
    Eigen::Matrix3d r_body_from_pitch = Eigen::Matrix3d::Identity();
    if (pose.has_tf_pitch_in_base) {
        r_body_from_pitch = pose.pitch_in_base_rot.toRotationMatrix();
    } else {
        const Eigen::AngleAxisd r_gy(cfg.yaw_sign * pose.gimbal_yaw, cfg.yaw_axis.normalized());
        const Eigen::AngleAxisd r_gp(
            cfg.pitch_sign * pose.gimbal_pitch, cfg.pitch_axis.normalized());
        r_body_from_pitch = (r_gy * r_gp).toRotationMatrix();
    }
    const Eigen::Matrix3d r_lvl_from_opt_raw =
        r_lvl_from_body * r_body_from_pitch * camera_mount_rotation_in_pitch(cfg);
    // Strip horizontal yaw so the returned matrix has zero yaw (pure roll/pitch leveling).
    const Eigen::Vector3d fwd = r_lvl_from_opt_raw.col(2);
    const double yaw = std::atan2(fwd.y(), fwd.x());
    return Eigen::AngleAxisd(-yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix()
         * r_lvl_from_opt_raw;
}

// Build full CameraPoseInOdom without double-counting yaw.
// - If camera_direct_pose == true (VSLAM / handheld / camera-VIO mode):
//     origin_odom = camera_position_odom, rotation = R_z(camera_yaw_odom) * R_leveled_from_optical.
// - If camera_direct_pose == false (robot-mounted gimbal mode):
//     origin_odom = base_odom_pos + R_odom_from_base * cam_in_base,
//     tilt (roll/pitch) uses camera internal IMU when available, horizontal look yaw uses
//     odom_yaw + gimbal_yaw_in_base (+ camera_yaw_deg).
inline CameraPoseInOdom compute_camera_pose_in_odom(
    const PoseSnapshot& pose, const GimbalExtrinsicsConfig& cfg, bool camera_direct_pose,
    bool use_camera_imu_attitude, const Eigen::Vector3d* direct_cam_pos = nullptr,
    double direct_cam_yaw = 0.0) {
    CameraPoseInOdom out;

    const Eigen::Matrix3d r_lvl_from_opt =
        compute_camera_leveled_from_optical(pose, cfg, use_camera_imu_attitude);

    if (camera_direct_pose) {
        const double yaw = direct_cam_pos != nullptr ? direct_cam_yaw : pose.odom_yaw;
        out.rotation_odom_from_optical =
            Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix() * r_lvl_from_opt;
        out.origin_odom = direct_cam_pos != nullptr ? *direct_cam_pos : pose.odom_position;
    } else {
        Eigen::Matrix3d r_body_from_pitch = Eigen::Matrix3d::Identity();
        Eigen::Vector3d cam_in_body = Eigen::Vector3d::Zero();
        if (pose.has_tf_pitch_in_base) {
            r_body_from_pitch = pose.pitch_in_base_rot.toRotationMatrix();
            const Eigen::Vector3d pitch_origin_b =
                pose.pitch_in_base_pos.squaredNorm() > 1e-8
                    ? pose.pitch_in_base_pos
                    : (cfg.gimbal_yaw_origin_m
                       + Eigen::AngleAxisd(cfg.yaw_sign * pose.gimbal_yaw, cfg.yaw_axis.normalized())
                                 .toRotationMatrix()
                             * cfg.gimbal_pitch_offset_m);
            cam_in_body = pitch_origin_b + r_body_from_pitch * cfg.camera_in_pitch_m;
        } else {
            const Eigen::AngleAxisd r_gy(cfg.yaw_sign * pose.gimbal_yaw, cfg.yaw_axis.normalized());
            const Eigen::AngleAxisd r_gp(
                cfg.pitch_sign * pose.gimbal_pitch, cfg.pitch_axis.normalized());
            r_body_from_pitch = (r_gy * r_gp).toRotationMatrix();
            cam_in_body = cfg.gimbal_yaw_origin_m
                        + r_gy.toRotationMatrix() * cfg.gimbal_pitch_offset_m
                        + r_body_from_pitch * cfg.camera_in_pitch_m;
        }

        const Eigen::Vector3d g_body =
            pose.body_orientation.conjugate() * (-Eigen::Vector3d::UnitZ());
        const Eigen::Matrix3d r_lvl_from_body = leveled_rotation_from_gravity(g_body);
        const Eigen::Matrix3d r_odom_from_lvl =
            Eigen::AngleAxisd(pose.odom_yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
        const Eigen::Matrix3d r_odom_from_body = r_odom_from_lvl * r_lvl_from_body;

        out.origin_odom = pose.odom_position + r_odom_from_body * cam_in_body;

        if (use_camera_imu_attitude && pose.has_camera_imu) {
            constexpr double kDeg2Rad = 3.14159265358979323846 / 180.0;
            const Eigen::Vector3d pitch_fwd_odom =
                r_odom_from_body * (r_body_from_pitch * Eigen::Vector3d::UnitX());
            const double look_yaw =
                std::atan2(pitch_fwd_odom.y(), pitch_fwd_odom.x()) + cfg.camera_yaw_deg * kDeg2Rad;
            out.rotation_odom_from_optical =
                Eigen::AngleAxisd(look_yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix()
                * r_lvl_from_opt;
        } else {
            out.rotation_odom_from_optical =
                r_odom_from_body * r_body_from_pitch * camera_mount_rotation_in_pitch(cfg);
        }
    }

    // Extract optical look yaw, pitch-down, and roll in odom frame for telemetry & FOV cone.
    const Eigen::Vector3d fwd = out.rotation_odom_from_optical.col(2);
    const Eigen::Vector3d right = out.rotation_odom_from_optical.col(0);
    const Eigen::Vector3d down = out.rotation_odom_from_optical.col(1);
    out.look_yaw_odom = std::atan2(fwd.y(), fwd.x());
    out.look_pitch_down_rad = std::atan2(-fwd.z(), std::hypot(fwd.x(), fwd.y()));
    out.look_roll_rad = std::atan2(-right.z(), -down.z());
    return out;
}

// Compact V2.0.2 closed-chain wheel-leg forward kinematics for dynamic base height estimation
// (decoupled from rmcs_core; matches support_geometry.hpp to < 1 mm across full leg travel).
inline std::optional<double> estimate_wheel_leg_base_height_m(
    const rmcs_description::wheel_leg::JointVector& q, const Eigen::Vector3d& gravity_body,
    double wheel_radius_m = 0.06) {
    const bool q_finite =
        std::all_of(q.begin(), q.end(), [](double v) { return std::isfinite(v); });
    if (!q_finite || !gravity_body.allFinite())
        return std::nullopt;
    const double g_norm = gravity_body.norm();
    if (g_norm < 1e-3)
        return std::nullopt;
    const Eigen::Vector3d g = gravity_body / g_norm;

    // 15-knot subsampled closed-chain lookup from V2.0.2 support_geometry.hpp (left leg).
    // Right leg is symmetric with negated delta and mirrored Y.
    constexpr int kKnots = 15;
    static constexpr std::array<double, kKnots> kDeltaL{
        -0.155825, -0.012175, 0.121101, 0.246721, 0.366542, 0.481871, 0.593655, 0.702599,
        0.809234,  0.913969,  1.017128, 1.118964, 1.219685, 1.319458, 1.438128};
    static constexpr std::array<double, kKnots> kWxL{
        -0.017094, -0.031687, -0.047638, -0.064824, -0.083115, -0.102372, -0.122448, -0.143190,
        -0.164441, -0.186039, -0.207818, -0.229615, -0.251262, -0.272595, -0.297552};
    static constexpr std::array<double, kKnots> kWzL{
        -0.159924, -0.176131, -0.191006, -0.204433, -0.216311, -0.226550, -0.235072, -0.241811,
        -0.246717, -0.249752, -0.250894, -0.250133, -0.247475, -0.242940, -0.235072};

    constexpr double kTau = 2.0 * 3.14159265358979323846;
    double h_sum = 0.0;
    int valid_legs = 0;

    for (int side = 0; side < 2; ++side) {
        const double sign = side == 0 ? 1.0 : -1.0;
        const int hip_idx = 2 * side;
        double delta_signed = sign * (q[hip_idx + 1] - q[hip_idx]);
        // Unwrap delta into valid closed-chain table window around midpoint 0.64 rad.
        delta_signed += std::nearbyint((0.64 - delta_signed) / kTau) * kTau;
        if (delta_signed < kDeltaL.front() - 0.15 || delta_signed > kDeltaL.back() + 0.15)
            continue;

        const double d_clamped = std::clamp(delta_signed, kDeltaL.front(), kDeltaL.back());
        const auto it = std::lower_bound(kDeltaL.begin(), kDeltaL.end(), d_clamped);
        const std::size_t upper =
            std::clamp<std::size_t>(static_cast<std::size_t>(it - kDeltaL.begin()), 1, kKnots - 1);
        const std::size_t lower = upper - 1;
        const double t =
            (d_clamped - kDeltaL[lower]) / std::max(kDeltaL[upper] - kDeltaL[lower], 1e-9);

        const Eigen::Vector3d hip_origin(0.0, sign * 0.1833, -0.00083 * sign);
        const Eigen::Vector3d wheel_zero(
            kWxL[lower] + t * (kWxL[upper] - kWxL[lower]), sign * 0.198,
            kWzL[lower] + t * (kWzL[upper] - kWzL[lower]));
        const Eigen::Vector3d hip_axis(0.0, sign, 0.0);

        const Eigen::Vector3d rel = wheel_zero - hip_origin;
        const double angle = q[hip_idx];
        const Eigen::Vector3d rotated = std::cos(angle) * rel + std::sin(angle) * hip_axis.cross(rel)
                                      + (1.0 - std::cos(angle)) * hip_axis * hip_axis.dot(rel);
        const Eigen::Vector3d wheel_center = hip_origin + rotated;
        const double axle_g = g.dot(hip_axis);
        const double leg_h =
            wheel_center.dot(g) + wheel_radius_m * std::sqrt(std::max(0.0, 1.0 - axle_g * axle_g));
        if (std::isfinite(leg_h) && leg_h > 0.10 && leg_h < 0.70) {
            h_sum += leg_h;
            ++valid_legs;
        }
    }

    if (valid_legs == 0)
        return std::nullopt;
    return h_sum / static_cast<double>(valid_legs);
}

class PoseHistoryBuffer {
public:
    using Clock = std::chrono::steady_clock;

    explicit PoseHistoryBuffer(std::size_t capacity = 2048)
        : capacity_(std::max<std::size_t>(capacity, 16)) {}

    void clear() {
        const std::scoped_lock lock(mutex_);
        buffer_.clear();
    }

    void push(const PoseSnapshot& snapshot) {
        if (!snapshot.valid)
            return;
        const std::scoped_lock lock(mutex_);
        if (!buffer_.empty() && snapshot.timestamp < buffer_.back().timestamp)
            return;
        buffer_.push_back(snapshot);
        while (buffer_.size() > capacity_)
            buffer_.pop_front();
    }

    [[nodiscard]] std::optional<PoseSnapshot> lookup(Clock::time_point target) const {
        const std::scoped_lock lock(mutex_);
        if (buffer_.empty())
            return std::nullopt;
        if (target <= buffer_.front().timestamp)
            return buffer_.front();
        if (target >= buffer_.back().timestamp)
            return buffer_.back();

        const auto right = std::lower_bound(
            buffer_.begin(), buffer_.end(), target,
            [](const PoseSnapshot& s, Clock::time_point t) { return s.timestamp < t; });
        if (right == buffer_.begin())
            return *right;
        if (right == buffer_.end())
            return buffer_.back();

        const auto left = right - 1;
        const double span =
            std::chrono::duration<double>(right->timestamp - left->timestamp).count();
        const double alpha =
            span > 1e-9
                ? std::clamp(
                      std::chrono::duration<double>(target - left->timestamp).count() / span, 0.0,
                      1.0)
                : 0.0;

        PoseSnapshot out;
        out.timestamp = target;
        out.odom_position =
            left->odom_position + alpha * (right->odom_position - left->odom_position);
        out.odom_yaw = left->odom_yaw + alpha * wrap_angle_diff(right->odom_yaw, left->odom_yaw);
        out.body_orientation = left->body_orientation.slerp(alpha, right->body_orientation);
        out.has_camera_imu = left->has_camera_imu && right->has_camera_imu;
        if (out.has_camera_imu) {
            out.camera_imu_orientation =
                left->camera_imu_orientation.slerp(alpha, right->camera_imu_orientation);
            out.camera_imu_yaw =
                left->camera_imu_yaw
                + alpha * wrap_angle_diff(right->camera_imu_yaw, left->camera_imu_yaw);
        }
        out.has_tf_pitch_in_base = left->has_tf_pitch_in_base && right->has_tf_pitch_in_base;
        if (out.has_tf_pitch_in_base) {
            out.pitch_in_base_rot = left->pitch_in_base_rot.slerp(alpha, right->pitch_in_base_rot);
            out.pitch_in_base_pos = left->pitch_in_base_pos
                                  + alpha * (right->pitch_in_base_pos - left->pitch_in_base_pos);
        }
        out.gimbal_yaw =
            left->gimbal_yaw + alpha * wrap_angle_diff(right->gimbal_yaw, left->gimbal_yaw);
        out.gimbal_pitch = left->gimbal_pitch + alpha * (right->gimbal_pitch - left->gimbal_pitch);
        out.has_leg_height = left->has_leg_height && right->has_leg_height;
        out.leg_height_m = left->leg_height_m + alpha * (right->leg_height_m - left->leg_height_m);
        out.valid = true;
        return out;
    }

private:
    const std::size_t capacity_;
    mutable std::mutex mutex_;
    std::deque<PoseSnapshot> buffer_;
};

} // namespace rmcs_elevation_mapping::kernel
