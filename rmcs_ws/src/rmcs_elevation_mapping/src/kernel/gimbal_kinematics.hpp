#pragma once

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <deque>
#include <mutex>
#include <optional>

#include <eigen3/Eigen/Geometry>
#include <rmcs_description/tf_description.hpp>

namespace rmcs_elevation_mapping::kernel {

struct GimbalExtrinsicsConfig {
    // BaseLink -> Gimbal yaw joint origin [m] (used when /tf has no GimbalCenterLink translation).
    Eigen::Vector3d gimbal_yaw_origin_m{0.0, 0.000871120294, 0.081496878158};
    // YawLink -> PitchLink joint offset [m].
    Eigen::Vector3d gimbal_pitch_offset_m{0.000288507117, 0.000441707624, 0.096998994296};
    // PitchLink -> Depth camera optical center [m].
    Eigen::Vector3d camera_in_pitch_m{0.109200492883, 0.042700172082, 0.030720127546};
    // Forward-downward camera mounting tilt in PitchLink [deg] (positive tilts lens downward).
    double camera_pitch_down_deg = 27.0;
    double camera_roll_deg = 0.0;
    double camera_yaw_deg = 0.0;
    // Joint rotation axes when falling back to scalar joint angles without /tf.
    Eigen::Vector3d yaw_axis = Eigen::Vector3d::UnitZ();
    Eigen::Vector3d pitch_axis = Eigen::Vector3d::UnitY();
    double yaw_sign = 1.0;
    double pitch_sign = 1.0;
    // Nominal standing base height above support ground [m].
    double nominal_base_height_m = 0.35;
};

struct PoseSnapshot {
    using Clock = std::chrono::steady_clock;

    Clock::time_point timestamp{};
    Eigen::Vector3d odom_position = Eigen::Vector3d::Zero();
    double odom_yaw = 0.0;
    Eigen::Quaterniond body_orientation = Eigen::Quaterniond::Identity();
    // Optional direct BaseLink <- PitchLink rotation extracted from RMCS /tf (fast_tf).
    bool has_tf_pitch_in_base = false;
    Eigen::Quaterniond pitch_in_base_rot = Eigen::Quaterniond::Identity();
    Eigen::Vector3d pitch_in_base_pos = Eigen::Vector3d::Zero();
    // Scalar gimbal joint angles (used for HUD/telemetry and fallback when /tf is unavailable).
    double gimbal_yaw = 0.0;
    double gimbal_pitch = 0.0;
    bool valid = false;
};

struct CameraPoseInOdom {
    Eigen::Matrix3d rotation_odom_from_optical = Eigen::Matrix3d::Identity();
    Eigen::Vector3d origin_odom = Eigen::Vector3d::Zero();
    double look_yaw_odom = 0.0;
    double look_pitch_down_rad = 0.0;
};

// Map RealSense optical frame (X right, Y down, Z forward) -> camera_link (X fwd, Y left, Z up).
inline Eigen::Matrix3d optical_to_camera_link_rotation() {
    Eigen::Matrix3d r;
    r << 0.0, 0.0, 1.0, -1.0, 0.0, 0.0, 0.0, -1.0, 0.0;
    return r;
}

// Body-leveled rotation (roll & pitch removed, zero yaw) from body-frame gravity vector.
inline Eigen::Matrix3d leveled_rotation_from_gravity(const Eigen::Vector3d& gravity_body) {
    const double norm = gravity_body.norm();
    if (!gravity_body.allFinite() || norm < 1e-6)
        return Eigen::Matrix3d::Identity();
    const Eigen::Vector3d up = -gravity_body / norm;
    Eigen::Vector3d forward = Eigen::Vector3d::UnitX() - up * up.x();
    const double fwd_norm = forward.norm();
    if (fwd_norm < 1e-6)
        forward = Eigen::Vector3d::UnitY().cross(up).normalized();
    else
        forward /= fwd_norm;
    const Eigen::Vector3d left = up.cross(forward).normalized();

    Eigen::Matrix3d r_leveled_from_body;
    r_leveled_from_body.row(0) = forward.transpose();
    r_leveled_from_body.row(1) = left.transpose();
    r_leveled_from_body.row(2) = up.transpose();
    return r_leveled_from_body;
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

inline CameraPoseInOdom compute_camera_pose_in_odom(
    const PoseSnapshot& pose, const GimbalExtrinsicsConfig& cfg, bool camera_imu_direct = false) {
    CameraPoseInOdom out;

    Eigen::Matrix3d r_body_from_pitch = Eigen::Matrix3d::Identity();
    Eigen::Vector3d cam_in_body = Eigen::Vector3d::Zero();

    if (pose.has_tf_pitch_in_base) {
        r_body_from_pitch = pose.pitch_in_base_rot.toRotationMatrix();
        // If RMCS /tf GimbalCenterLink is identity (0,0,0), add configured CAD origin offset.
        const Eigen::Vector3d pitch_origin_b =
            pose.pitch_in_base_pos.squaredNorm() > 1e-8
                ? pose.pitch_in_base_pos
                : (cfg.gimbal_yaw_origin_m
                   + Eigen::AngleAxisd(cfg.yaw_sign * pose.gimbal_yaw, cfg.yaw_axis.normalized())
                             .toRotationMatrix()
                         * cfg.gimbal_pitch_offset_m);
        cam_in_body = pitch_origin_b + r_body_from_pitch * cfg.camera_in_pitch_m;
    } else {
        const Eigen::AngleAxisd r_gimbal_yaw(
            cfg.yaw_sign * pose.gimbal_yaw, cfg.yaw_axis.normalized());
        const Eigen::AngleAxisd r_gimbal_pitch(
            cfg.pitch_sign * pose.gimbal_pitch, cfg.pitch_axis.normalized());
        const Eigen::Matrix3d r_yaw_mat = r_gimbal_yaw.toRotationMatrix();
        r_body_from_pitch = (r_gimbal_yaw * r_gimbal_pitch).toRotationMatrix();
        cam_in_body = cfg.gimbal_yaw_origin_m + r_yaw_mat * cfg.gimbal_pitch_offset_m
                    + r_body_from_pitch * cfg.camera_in_pitch_m;
    }

    if (camera_imu_direct) {
        const Eigen::Matrix3d r_odom_yaw =
            Eigen::AngleAxisd(pose.odom_yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
        const Eigen::Matrix3d r_world_from_cam =
            r_odom_yaw * r_body_from_pitch * pose.body_orientation.toRotationMatrix();
        out.rotation_odom_from_optical = r_world_from_cam * optical_to_camera_link_rotation();
        out.origin_odom = pose.odom_position + r_odom_yaw * cam_in_body;
    } else {
        const Eigen::Vector3d gravity_body =
            pose.body_orientation.conjugate() * (-Eigen::Vector3d::UnitZ());
        const Eigen::Matrix3d r_leveled_from_body = leveled_rotation_from_gravity(gravity_body);
        const Eigen::Matrix3d r_odom_from_leveled =
            Eigen::AngleAxisd(pose.odom_yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
        const Eigen::Matrix3d r_odom_from_body = r_odom_from_leveled * r_leveled_from_body;

        out.rotation_odom_from_optical =
            r_odom_from_body * r_body_from_pitch * camera_mount_rotation_in_pitch(cfg);
        out.origin_odom = pose.odom_position + r_odom_from_body * cam_in_body;
    }

    // Forward optical axis (+Z in optical frame) in odom coordinates for FOV visualization.
    const Eigen::Vector3d fwd = out.rotation_odom_from_optical.col(2);
    out.look_yaw_odom = std::atan2(fwd.y(), fwd.x());
    out.look_pitch_down_rad = std::atan2(-fwd.z(), std::hypot(fwd.x(), fwd.y()));
    return out;
}

inline double wrap_angle_diff(double a, double b) {
    return std::atan2(std::sin(a - b), std::cos(a - b));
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
        out.has_tf_pitch_in_base = left->has_tf_pitch_in_base && right->has_tf_pitch_in_base;
        if (out.has_tf_pitch_in_base) {
            out.pitch_in_base_rot = left->pitch_in_base_rot.slerp(alpha, right->pitch_in_base_rot);
            out.pitch_in_base_pos = left->pitch_in_base_pos
                                  + alpha * (right->pitch_in_base_pos - left->pitch_in_base_pos);
        }
        out.gimbal_yaw =
            left->gimbal_yaw + alpha * wrap_angle_diff(right->gimbal_yaw, left->gimbal_yaw);
        out.gimbal_pitch = left->gimbal_pitch + alpha * (right->gimbal_pitch - left->gimbal_pitch);
        out.valid = true;
        return out;
    }

private:
    const std::size_t capacity_;
    mutable std::mutex mutex_;
    std::deque<PoseSnapshot> buffer_;
};

} // namespace rmcs_elevation_mapping::kernel
