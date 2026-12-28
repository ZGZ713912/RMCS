#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <vector>

#include <eigen3/Eigen/Core>
#include <eigen3/Eigen/Geometry>
#include <realsense_camera/depth_frame.hpp>

#include "kernel/gimbal_kinematics.hpp"

namespace rmcs_elevation_mapping::kernel {

struct ElevationMapConfig {
    double map_length_m = 4.0;
    double resolution_m = 0.04;

    double sensor_noise_base_m2 = 1.0e-4;
    double sensor_noise_factor = 0.004;
    double mahalanobis_thresh = 2.5;
    double outlier_variance = 0.015;
    double initial_variance = 100.0;
    double min_variance = 1.0e-4;
    double max_variance = 1.0;
    int wall_num_thresh = 8;
    bool enable_edge_sharpen = true;

    double min_valid_distance_m = 0.22;
    double max_valid_distance_m = 3.20;
    double max_height_above_sensor_m = 1.20;
    double ramped_height_range_a = 0.45;
    double ramped_height_range_b = 1.00;
    double ramped_height_range_c = 0.55;
    double self_filter_radius_xy_m = 0.18;
    double self_filter_z_min_m = -0.32;
    double self_filter_z_max_m = 0.35;
    bool enable_self_filter = false;

    bool enable_drift_compensation = true;
    double drift_compensation_variance_inlier = 0.05;
    double traversability_inlier = 0.85;
    double drift_compensation_alpha = 0.15;
    double max_drift_m = 0.10;
    int min_height_drift_cnt = 24;

    bool enable_visibility_cleanup = true;
    int ray_stride = 12;
    double cleanup_step = 0.15;
    double cleanup_cos_thresh = 0.15;
    double cleanup_grace_s = 0.50;
    double cleanup_margin_m = 0.035;

    // Long-horizon zone-aware blind-spot memory (20-30+ s under-chassis retention).
    double time_variance_per_s = 0.004;
    double blind_zone_variance_scale = 0.15;
    double blind_zone_radius_m = 0.85;
    double blind_zone_x_min_m = -0.55;
    double blind_zone_x_max_m = 0.70;
    double odom_variance_per_m = 0.003;
    double odom_variance_per_rad = 1.0e-5;
    double max_age_s = 30.0;
    double confidence_variance_scale = 0.06;

    int inpaint_iterations = 2;
    int pixel_stride = 4;

    double local_x_min_m = -0.44;
    double local_x_max_m = 1.56;
    double local_y_min_m = -0.56;
    double local_y_max_m = 0.56;
    double local_resolution_m = 0.08;
    double height_scale_m = 0.50;

    double left_wheel_y_m = 0.22;
    double right_wheel_y_m = -0.22;
    double profile_x_min_m = -0.40;
    double profile_x_max_m = 1.55;
    double profile_step_m = 0.05;

    [[nodiscard]] int cell_n() const {
        return std::max(8, static_cast<int>(std::lround(map_length_m / resolution_m)));
    }
    [[nodiscard]] int local_nx() const {
        return std::max(
            2, static_cast<int>(std::lround((local_x_max_m - local_x_min_m) / local_resolution_m))
                   + 1);
    }
    [[nodiscard]] int local_ny() const {
        return std::max(
            2, static_cast<int>(std::lround((local_y_max_m - local_y_min_m) / local_resolution_m))
                   + 1);
    }
    [[nodiscard]] int profile_points() const {
        return std::max(
            2, static_cast<int>(std::lround((profile_x_max_m - profile_x_min_m) / profile_step_m))
                   + 1);
    }
};

struct ElevationPointCloudItem {
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;
    float confidence = 0.0f;
    float variance = 0.0f;
    float age_s = 0.0f;
};

struct ElevationMapStatistics {
    std::size_t valid_cells = 0;
    std::size_t total_cells = 0;
    std::size_t fused_points_last_frame = 0;
    double under_chassis_coverage = 0.0;
    double cumulative_drift_z_m = 0.0;
    float min_elevation_m = 0.0f;
    float max_elevation_m = 0.0f;
};

struct DenseGridSnapshot {
    int n = 0;
    double resolution_m = 0.04;
    double half_length_m = 2.0;
    Eigen::Vector3d center = Eigen::Vector3d::Zero();
    Eigen::Vector2d robot_xy = Eigen::Vector2d::Zero();
    double robot_yaw = 0.0;
    std::vector<float> elevation;  // [n * n], logical (ix * n + iy), NaN if invalid.
    std::vector<float> confidence; // [n * n], [0, 1].
    std::vector<float> age_s;      // [n * n].
};

// Odom-aligned rolling 2.5D elevation map modeled after leggedrobotics/elevation_mapping_cupy
// with O(1) modular ring-buffer shifting and long-horizon under-chassis blind-spot memory.
class ElevationMapCore {
public:
    explicit ElevationMapCore(const ElevationMapConfig& config = {})
        : cfg_(config)
        , n_(config.cell_n())
        , total_cells_(static_cast<std::size_t>(n_) * static_cast<std::size_t>(n_))
        , half_length_(0.5 * static_cast<double>(n_) * config.resolution_m) {
        allocate();
        reset(Eigen::Vector3d::Zero(), 0.0);
    }

    [[nodiscard]] const ElevationMapConfig& config() const noexcept { return cfg_; }
    [[nodiscard]] int cell_n() const noexcept { return n_; }
    [[nodiscard]] const Eigen::Vector3d& center() const noexcept { return center_; }
    [[nodiscard]] const Eigen::Vector2d& robot_xy() const noexcept { return robot_xy_; }
    [[nodiscard]] double robot_yaw() const noexcept { return robot_yaw_; }
    [[nodiscard]] double cumulative_drift_z() const noexcept { return cumulative_drift_z_; }

    void reset(
        const Eigen::Vector3d& initial_position = Eigen::Vector3d::Zero(), double initial_yaw = 0.0,
        bool seed_under_chassis = false, double seed_height_rel_m = 0.0,
        double seed_radius_m = 0.35) {
        const double res = cfg_.resolution_m;
        center_.x() = std::round(initial_position.x() / res) * res;
        center_.y() = std::round(initial_position.y() / res) * res;
        center_.z() = initial_position.z();
        robot_xy_ = initial_position.head<2>();
        robot_yaw_ = initial_yaw;
        origin_ix_ = 0;
        origin_iy_ = 0;
        cumulative_drift_z_ = 0.0;
        last_fused_points_ = 0;

        for (std::size_t idx = 0; idx < total_cells_; ++idx)
            clear_storage_cell(idx);

        if (seed_under_chassis) {
            const double r2_lim = seed_radius_m * seed_radius_m;
            for (int ix = 0; ix < n_; ++ix) {
                const double cx = cell_center_x(ix);
                for (int iy = 0; iy < n_; ++iy) {
                    const double cy = cell_center_y(iy);
                    if (cx * cx + cy * cy <= r2_lim) {
                        const std::size_t idx = storage_index(ix, iy);
                        elevation_[idx] = static_cast<float>(seed_height_rel_m);
                        variance_[idx] = 0.02f;
                        is_valid_[idx] = 1.0f;
                        time_since_update_[idx] = 0.0f;
                        upper_bound_[idx] = static_cast<float>(seed_height_rel_m);
                        is_upper_bound_[idx] = 0.0f;
                    }
                }
            }
        }
    }

    void move_to(
        const Eigen::Vector3d& odom_position, double odom_yaw, double dt_s, double slip_mag = 0.0,
        bool airborne = false) {
        const double res = cfg_.resolution_m;
        const double step_dist = (odom_position.head<2>() - robot_xy_).norm();
        const double dyaw = std::abs(wrap_angle_diff(odom_yaw, robot_yaw_));

        const int shift_x = static_cast<int>(std::lround((odom_position.x() - center_.x()) / res));
        const int shift_y = static_cast<int>(std::lround((odom_position.y() - center_.y()) / res));
        if (shift_x != 0 || shift_y != 0) {
            roll_grid_integer(shift_x, shift_y);
            center_.x() += static_cast<double>(shift_x) * res;
            center_.y() += static_cast<double>(shift_y) * res;
        }

        const double dz = odom_position.z() - center_.z();
        if (std::abs(dz) > 1e-9) {
            const float dz_f = static_cast<float>(dz);
            for (std::size_t idx = 0; idx < total_cells_; ++idx) {
                if (is_valid_[idx] > 0.5f) {
                    elevation_[idx] -= dz_f;
                    upper_bound_[idx] -= dz_f;
                } else if (is_upper_bound_[idx] > 0.5f) {
                    upper_bound_[idx] -= dz_f;
                }
            }
            center_.z() = odom_position.z();
        }

        robot_xy_ = odom_position.head<2>();
        robot_yaw_ = odom_yaw;

        if (dt_s <= 0.0 || !std::isfinite(dt_s))
            return;

        const double cos_y = std::cos(robot_yaw_);
        const double sin_y = std::sin(robot_yaw_);
        const double rx_rel = robot_xy_.x() - center_.x();
        const double ry_rel = robot_xy_.y() - center_.y();
        const double blind_r2 = cfg_.blind_zone_radius_m * cfg_.blind_zone_radius_m;
        const double base_motion_var = cfg_.odom_variance_per_m * step_dist
                                     + (slip_mag > 0.0 ? 0.02 * slip_mag * dt_s : 0.0)
                                     + (airborne ? 0.06 * dt_s : 0.0);
        const double inv_blind_r = 1.0 / std::max(cfg_.blind_zone_radius_m, 1e-3);
        const float dt_f = static_cast<float>(dt_s);
        const float max_age_f = static_cast<float>(cfg_.max_age_s);
        const float max_var_f = static_cast<float>(cfg_.max_variance);
        const float init_var_f = static_cast<float>(cfg_.initial_variance);

        for (int ix = 0; ix < n_; ++ix) {
            const double dx_map = cell_center_x(ix) - rx_rel;
            for (int iy = 0; iy < n_; ++iy) {
                const std::size_t idx = storage_index(ix, iy);
                if (is_valid_[idx] <= 0.5f)
                    continue;

                const double dy_map = cell_center_y(iy) - ry_rel;
                const double r2 = dx_map * dx_map + dy_map * dy_map;
                const double x_body = cos_y * dx_map + sin_y * dy_map;
                const bool in_blind =
                    (r2 <= blind_r2)
                    || (x_body >= cfg_.blind_zone_x_min_m && x_body <= cfg_.blind_zone_x_max_m);

                const double time_var = cfg_.time_variance_per_s
                                      * (in_blind ? cfg_.blind_zone_variance_scale : 1.0) * dt_s;
                const double r_scale = std::clamp(std::sqrt(r2) * inv_blind_r, 0.1, 2.0);
                const double yaw_var = cfg_.odom_variance_per_rad * dyaw * r_scale;

                time_since_update_[idx] = std::min(time_since_update_[idx] + dt_f, max_age_f);
                variance_[idx] = std::min(
                    variance_[idx] + static_cast<float>(time_var + yaw_var + base_motion_var),
                    init_var_f);

                if (variance_[idx] > max_var_f)
                    clear_storage_cell(idx);
            }
        }
    }

    std::size_t update_from_depth(
        const realsense_camera::DepthFrame& frame, const CameraPoseInOdom& camera_pose,
        const PoseSnapshot* body_pose_for_self_filter = nullptr,
        bool allow_drift_compensation = true) {
        if (!frame.valid())
            return 0;

        const auto& intr = frame.intrinsics;
        const int stride = std::max(1, cfg_.pixel_stride);
        const double inv_fx = 1.0 / intr.fx;
        const double inv_fy = 1.0 / intr.fy;
        const double depth_scale = intr.depth_scale_m;

        const Eigen::Vector3d sensor_rel = camera_pose.origin_odom - center_;
        const Eigen::Matrix3d& r_cam = camera_pose.rotation_odom_from_optical;

        const double min_d2 = cfg_.min_valid_distance_m * cfg_.min_valid_distance_m;
        const double max_d2 = cfg_.max_valid_distance_m * cfg_.max_valid_distance_m;
        const double res = cfg_.resolution_m;

        Eigen::Matrix3d r_body_from_odom = Eigen::Matrix3d::Identity();
        Eigen::Vector3d body_rel = Eigen::Vector3d::Zero();
        const bool do_self_filter = cfg_.enable_self_filter && body_pose_for_self_filter != nullptr
                                 && body_pose_for_self_filter->valid;
        if (do_self_filter) {
            const Eigen::Vector3d g_b = body_pose_for_self_filter->body_orientation.conjugate()
                                      * (-Eigen::Vector3d::UnitZ());
            const Eigen::Matrix3d r_lvl_from_b = leveled_rotation_from_gravity(g_b);
            const Eigen::Matrix3d r_odom_from_b =
                Eigen::AngleAxisd(body_pose_for_self_filter->odom_yaw, Eigen::Vector3d::UnitZ())
                    .toRotationMatrix()
                * r_lvl_from_b;
            r_body_from_odom = r_odom_from_b.transpose();
            body_rel = body_pose_for_self_filter->odom_position - center_;
        }

        projected_points_.clear();
        projected_points_.reserve(
            static_cast<std::size_t>((intr.height / stride + 1) * (intr.width / stride + 1)));

        for (int v = 0; v < intr.height; v += stride) {
            const std::uint16_t* row =
                frame.data.data()
                + static_cast<std::size_t>(v) * static_cast<std::size_t>(intr.width);
            const double y_norm = (static_cast<double>(v) - intr.cy) * inv_fy;
            for (int u = 0; u < intr.width; u += stride) {
                const std::uint16_t raw = row[u];
                if (raw == 0)
                    continue;
                const double z_opt = static_cast<double>(raw) * depth_scale;
                if (z_opt < cfg_.min_valid_distance_m || z_opt > cfg_.max_valid_distance_m)
                    continue;

                const Eigen::Vector3d p_opt(
                    (static_cast<double>(u) - intr.cx) * inv_fx * z_opt, y_norm * z_opt, z_opt);
                const Eigen::Vector3d p_rel = r_cam * p_opt + sensor_rel;

                const double d2 = (p_rel - sensor_rel).squaredNorm();
                if (d2 < min_d2 || d2 > max_d2)
                    continue;

                const double dxy =
                    std::max(std::hypot(p_rel.x(), p_rel.y()) - cfg_.ramped_height_range_b, 0.0);
                const double z_lim = dxy * cfg_.ramped_height_range_a + cfg_.ramped_height_range_c;
                const double dz_sensor = p_rel.z() - sensor_rel.z();
                if (dz_sensor > z_lim || dz_sensor > cfg_.max_height_above_sensor_m)
                    continue;

                if (do_self_filter) {
                    const Eigen::Vector3d p_body = r_body_from_odom * (p_rel - body_rel);
                    if (p_body.head<2>().squaredNorm()
                            <= cfg_.self_filter_radius_xy_m * cfg_.self_filter_radius_xy_m
                        && p_body.z() >= cfg_.self_filter_z_min_m
                        && p_body.z() <= cfg_.self_filter_z_max_m) {
                        continue;
                    }
                }

                const int ix = static_cast<int>(std::floor((p_rel.x() + half_length_) / res));
                const int iy = static_cast<int>(std::floor((p_rel.y() + half_length_) / res));
                if (ix <= 0 || ix >= n_ - 1 || iy <= 0 || iy >= n_ - 1)
                    continue;

                projected_points_.push_back(
                    ProjectedPoint{
                        static_cast<float>(p_rel.x()),
                        static_cast<float>(p_rel.y()),
                        static_cast<float>(p_rel.z()),
                        static_cast<float>(d2),
                        static_cast<std::uint32_t>(storage_index(ix, iy)),
                    });
            }
        }

        last_fused_points_ = projected_points_.size();
        if (projected_points_.empty())
            return 0;

        fuse_projected_points(sensor_rel, allow_drift_compensation);
        return projected_points_.size();
    }

    void sample_local_patch(std::vector<double>& out_flat, bool use_inpainted = true) const {
        const int lnx = cfg_.local_nx();
        const int lny = cfg_.local_ny();
        const std::size_t plane = static_cast<std::size_t>(lnx) * static_cast<std::size_t>(lny);
        out_flat.assign(4 * plane, 0.0);

        std::vector<float> filled_h;
        std::vector<std::uint8_t> filled_mask;
        if (use_inpainted && cfg_.inpaint_iterations > 0)
            build_inpainted_layer(filled_h, filled_mask);

        const double cos_y = std::cos(robot_yaw_);
        const double sin_y = std::sin(robot_yaw_);
        const double dx_c = robot_xy_.x() - center_.x();
        const double dy_c = robot_xy_.y() - center_.y();

        for (int ix = 0; ix < lnx; ++ix) {
            const double xb =
                cfg_.local_x_min_m + static_cast<double>(ix) * cfg_.local_resolution_m;
            for (int iy = 0; iy < lny; ++iy) {
                const double yb =
                    cfg_.local_y_min_m + static_cast<double>(iy) * cfg_.local_resolution_m;
                const double xg = cos_y * xb - sin_y * yb + dx_c;
                const double yg = sin_y * xb + cos_y * yb + dy_c;

                const auto s = sample_grid_bilinear(
                    xg, yg, use_inpainted ? &filled_h : nullptr,
                    use_inpainted ? &filled_mask : nullptr);
                const std::size_t p = static_cast<std::size_t>(ix) * static_cast<std::size_t>(lny)
                                    + static_cast<std::size_t>(iy);
                out_flat[p] = s.height_norm;
                out_flat[plane + p] = s.confidence;
                out_flat[2 * plane + p] = s.age_norm;
                out_flat[3 * plane + p] = s.upper_bound_norm;
            }
        }
    }

    void sample_wheel_profiles(std::vector<double>& out_flat, bool use_inpainted = true) const {
        const int p_cnt = cfg_.profile_points();
        out_flat.assign(static_cast<std::size_t>(2 * p_cnt * 3), 0.0);

        std::vector<float> filled_h;
        std::vector<std::uint8_t> filled_mask;
        if (use_inpainted && cfg_.inpaint_iterations > 0)
            build_inpainted_layer(filled_h, filled_mask);

        const double cos_y = std::cos(robot_yaw_);
        const double sin_y = std::sin(robot_yaw_);
        const double dx_c = robot_xy_.x() - center_.x();
        const double dy_c = robot_xy_.y() - center_.y();
        const std::array<double, 2> wheel_y{cfg_.left_wheel_y_m, cfg_.right_wheel_y_m};

        for (int side = 0; side < 2; ++side) {
            const double yb = wheel_y[static_cast<std::size_t>(side)];
            for (int ip = 0; ip < p_cnt; ++ip) {
                const double xb =
                    cfg_.profile_x_min_m + static_cast<double>(ip) * cfg_.profile_step_m;
                const double xg = cos_y * xb - sin_y * yb + dx_c;
                const double yg = sin_y * xb + cos_y * yb + dy_c;
                const auto s = sample_grid_bilinear(
                    xg, yg, use_inpainted ? &filled_h : nullptr,
                    use_inpainted ? &filled_mask : nullptr);
                const std::size_t base = static_cast<std::size_t>((side * p_cnt + ip) * 3);
                out_flat[base + 0] = s.height_norm;
                out_flat[base + 1] = s.confidence;
                out_flat[base + 2] = s.age_norm;
            }
        }
    }

    void extract_dense_snapshot(DenseGridSnapshot& out) const {
        out.n = n_;
        out.resolution_m = cfg_.resolution_m;
        out.half_length_m = half_length_;
        out.center = center_;
        out.robot_xy = robot_xy_;
        out.robot_yaw = robot_yaw_;
        out.elevation.resize(total_cells_);
        out.confidence.resize(total_cells_);
        out.age_s.resize(total_cells_);

        const float nan_val = std::numeric_limits<float>::quiet_NaN();
        for (int ix = 0; ix < n_; ++ix) {
            for (int iy = 0; iy < n_; ++iy) {
                const std::size_t dst = static_cast<std::size_t>(ix * n_ + iy);
                const std::size_t st = storage_index(ix, iy);
                if (is_valid_[st] > 0.5f) {
                    out.elevation[dst] = elevation_[st];
                    out.confidence[dst] = cell_confidence(st);
                    out.age_s[dst] = time_since_update_[st];
                } else {
                    out.elevation[dst] = nan_val;
                    out.confidence[dst] = 0.0f;
                    out.age_s[dst] = static_cast<float>(cfg_.max_age_s);
                }
            }
        }
    }

    void extract_point_cloud(std::vector<ElevationPointCloudItem>& out_cloud) const {
        out_cloud.clear();
        out_cloud.reserve(total_cells_ / 2);
        for (int ix = 0; ix < n_; ++ix) {
            const float wx = static_cast<float>(center_.x() + cell_center_x(ix));
            for (int iy = 0; iy < n_; ++iy) {
                const std::size_t idx = storage_index(ix, iy);
                if (is_valid_[idx] <= 0.5f)
                    continue;
                const float wy = static_cast<float>(center_.y() + cell_center_y(iy));
                const float wz = static_cast<float>(center_.z()) + elevation_[idx];
                out_cloud.push_back(
                    ElevationPointCloudItem{
                        wx, wy, wz, cell_confidence(idx), variance_[idx], time_since_update_[idx]});
            }
        }
    }

    void extract_local_patch_cloud(
        std::vector<ElevationPointCloudItem>& out_cloud, bool use_inpainted = true) const {
        const int lnx = cfg_.local_nx();
        const int lny = cfg_.local_ny();
        out_cloud.clear();
        out_cloud.reserve(static_cast<std::size_t>(lnx * lny));

        std::vector<float> filled_h;
        std::vector<std::uint8_t> filled_mask;
        if (use_inpainted && cfg_.inpaint_iterations > 0)
            build_inpainted_layer(filled_h, filled_mask);

        const double cos_y = std::cos(robot_yaw_);
        const double sin_y = std::sin(robot_yaw_);
        const double dx_c = robot_xy_.x() - center_.x();
        const double dy_c = robot_xy_.y() - center_.y();

        for (int ix = 0; ix < lnx; ++ix) {
            const double xb =
                cfg_.local_x_min_m + static_cast<double>(ix) * cfg_.local_resolution_m;
            for (int iy = 0; iy < lny; ++iy) {
                const double yb =
                    cfg_.local_y_min_m + static_cast<double>(iy) * cfg_.local_resolution_m;
                const double xg = cos_y * xb - sin_y * yb + dx_c;
                const double yg = sin_y * xb + cos_y * yb + dy_c;
                const auto s = sample_grid_bilinear(
                    xg, yg, use_inpainted ? &filled_h : nullptr,
                    use_inpainted ? &filled_mask : nullptr);
                if (s.confidence <= 1e-3 && !s.has_height)
                    continue;
                out_cloud.push_back(
                    ElevationPointCloudItem{
                        static_cast<float>(xb),
                        static_cast<float>(yb),
                        static_cast<float>(s.height_norm * cfg_.height_scale_m),
                        static_cast<float>(s.confidence),
                        0.0f,
                        static_cast<float>(s.age_norm * cfg_.max_age_s),
                    });
            }
        }
    }

    void extract_occupancy_grid(
        std::vector<std::int8_t>& out_data, double z_min_rel_m = -0.60,
        double z_max_rel_m = 0.40) const {
        out_data.assign(total_cells_, static_cast<std::int8_t>(-1));
        const double inv_span = 1.0 / std::max(z_max_rel_m - z_min_rel_m, 1e-3);
        for (int iy = 0; iy < n_; ++iy) {
            for (int ix = 0; ix < n_; ++ix) {
                const std::size_t idx = storage_index(ix, iy);
                if (is_valid_[idx] <= 0.5f)
                    continue;
                const double norm = std::clamp(
                    (static_cast<double>(elevation_[idx]) - z_min_rel_m) * inv_span, 0.0, 1.0);
                out_data
                    [static_cast<std::size_t>(iy) * static_cast<std::size_t>(n_)
                     + static_cast<std::size_t>(ix)] =
                        static_cast<std::int8_t>(std::lround(norm * 100.0));
            }
        }
    }

    [[nodiscard]] ElevationMapStatistics statistics() const {
        ElevationMapStatistics st;
        st.total_cells = total_cells_;
        st.fused_points_last_frame = last_fused_points_;
        st.cumulative_drift_z_m = cumulative_drift_z_;
        float zmin = std::numeric_limits<float>::infinity();
        float zmax = -std::numeric_limits<float>::infinity();
        for (std::size_t idx = 0; idx < total_cells_; ++idx) {
            if (is_valid_[idx] > 0.5f) {
                ++st.valid_cells;
                zmin = std::min(zmin, elevation_[idx]);
                zmax = std::max(zmax, elevation_[idx]);
            }
        }
        if (st.valid_cells > 0) {
            st.min_elevation_m = zmin;
            st.max_elevation_m = zmax;
        }
        st.under_chassis_coverage = compute_under_chassis_coverage();
        return st;
    }

private:
    struct ProjectedPoint {
        float x;
        float y;
        float z;
        float dist2;
        std::uint32_t storage_idx;
    };

    struct SampledCell {
        double height_norm = 0.0;
        double confidence = 0.0;
        double age_norm = 1.0;
        double upper_bound_norm = 0.0;
        bool has_height = false;
    };

    void allocate() {
        elevation_.resize(total_cells_);
        variance_.resize(total_cells_);
        is_valid_.resize(total_cells_);
        time_since_update_.resize(total_cells_);
        upper_bound_.resize(total_cells_);
        is_upper_bound_.resize(total_cells_);
        traversability_.resize(total_cells_);
        normal_x_.resize(total_cells_);
        normal_y_.resize(total_cells_);
        normal_z_.resize(total_cells_);

        acc_h_.resize(total_cells_);
        acc_v_.resize(total_cells_);
        acc_cnt_.resize(total_cells_);
        hit_cnt_.resize(total_cells_);
        cell_max_z_.resize(total_cells_);
        touched_cells_.reserve(total_cells_ / 4);
    }

    [[nodiscard]] int wrap_idx(int i) const noexcept {
        const int r = i % n_;
        return r < 0 ? r + n_ : r;
    }

    [[nodiscard]] std::size_t storage_index(int ix, int iy) const noexcept {
        const int sx = wrap_idx(ix + origin_ix_);
        const int sy = wrap_idx(iy + origin_iy_);
        return static_cast<std::size_t>(sx) * static_cast<std::size_t>(n_)
             + static_cast<std::size_t>(sy);
    }

    [[nodiscard]] double cell_center_x(int ix) const noexcept {
        return -half_length_ + (static_cast<double>(ix) + 0.5) * cfg_.resolution_m;
    }

    [[nodiscard]] double cell_center_y(int iy) const noexcept {
        return -half_length_ + (static_cast<double>(iy) + 0.5) * cfg_.resolution_m;
    }

    void clear_storage_cell(std::size_t idx) noexcept {
        elevation_[idx] = 0.0f;
        variance_[idx] = static_cast<float>(cfg_.initial_variance);
        is_valid_[idx] = 0.0f;
        time_since_update_[idx] = static_cast<float>(cfg_.max_age_s);
        upper_bound_[idx] = 0.0f;
        is_upper_bound_[idx] = 0.0f;
        traversability_[idx] = 1.0f;
        normal_x_[idx] = 0.0f;
        normal_y_[idx] = 0.0f;
        normal_z_[idx] = 1.0f;
    }

    void roll_grid_integer(int shift_x, int shift_y) noexcept {
        if (std::abs(shift_x) >= n_ || std::abs(shift_y) >= n_) {
            origin_ix_ = 0;
            origin_iy_ = 0;
            for (std::size_t idx = 0; idx < total_cells_; ++idx)
                clear_storage_cell(idx);
            return;
        }
        origin_ix_ = wrap_idx(origin_ix_ + shift_x);
        origin_iy_ = wrap_idx(origin_iy_ + shift_y);

        if (shift_x > 0) {
            for (int ix = n_ - shift_x; ix < n_; ++ix)
                for (int iy = 0; iy < n_; ++iy)
                    clear_storage_cell(storage_index(ix, iy));
        } else if (shift_x < 0) {
            for (int ix = 0; ix < -shift_x; ++ix)
                for (int iy = 0; iy < n_; ++iy)
                    clear_storage_cell(storage_index(ix, iy));
        }

        if (shift_y > 0) {
            for (int ix = 0; ix < n_; ++ix)
                for (int iy = n_ - shift_y; iy < n_; ++iy)
                    clear_storage_cell(storage_index(ix, iy));
        } else if (shift_y < 0) {
            for (int ix = 0; ix < n_; ++ix)
                for (int iy = 0; iy < -shift_y; ++iy)
                    clear_storage_cell(storage_index(ix, iy));
        }
    }

    [[nodiscard]] float cell_confidence(std::size_t idx) const noexcept {
        if (is_valid_[idx] <= 0.5f)
            return 0.0f;
        return std::clamp(
            std::exp(-variance_[idx] / static_cast<float>(cfg_.confidence_variance_scale)), 0.0f,
            1.0f);
    }

    void fuse_projected_points(
        const Eigen::Vector3d& sensor_rel, bool allow_drift_compensation) {
        const float min_var_f = static_cast<float>(cfg_.min_variance);
        const float max_var_f = static_cast<float>(cfg_.max_variance);
        const float init_var_f = static_cast<float>(cfg_.initial_variance);
        const float maha_f = static_cast<float>(cfg_.mahalanobis_thresh);
        const float out_var_f = static_cast<float>(cfg_.outlier_variance);
        const float noise_base_f = static_cast<float>(cfg_.sensor_noise_base_m2);
        const float noise_fac_f = static_cast<float>(cfg_.sensor_noise_factor);

        if (cfg_.enable_drift_compensation && allow_drift_compensation) {
            double err_sum = 0.0;
            int err_cnt = 0;
            const float drift_var_lim = static_cast<float>(cfg_.drift_compensation_variance_inlier);
            const float trav_lim = static_cast<float>(cfg_.traversability_inlier);
            for (const auto& pt : projected_points_) {
                const std::size_t idx = pt.storage_idx;
                if (is_valid_[idx] <= 0.5f || variance_[idx] >= drift_var_lim
                    || traversability_[idx] <= trav_lim)
                    continue;
                const float sigma_h = std::sqrt(std::max(variance_[idx], min_var_f));
                const float err = pt.z - elevation_[idx];
                if (std::abs(err) < sigma_h * maha_f) {
                    err_sum += static_cast<double>(err);
                    ++err_cnt;
                }
            }
            if (err_cnt >= cfg_.min_height_drift_cnt) {
                const double mean_err = err_sum / static_cast<double>(err_cnt);
                if (std::abs(mean_err) < cfg_.max_drift_m) {
                    const double dz = mean_err * cfg_.drift_compensation_alpha;
                    const float dz_f = static_cast<float>(dz);
                    for (std::size_t idx = 0; idx < total_cells_; ++idx) {
                        if (is_valid_[idx] > 0.5f) {
                            elevation_[idx] += dz_f;
                            upper_bound_[idx] += dz_f;
                        } else if (is_upper_bound_[idx] > 0.5f) {
                            upper_bound_[idx] += dz_f;
                        }
                    }
                    cumulative_drift_z_ += dz;
                }
            }
        }

        touched_cells_.clear();
        for (const auto& pt : projected_points_) {
            const std::size_t idx = pt.storage_idx;
            if (hit_cnt_[idx] == 0) {
                touched_cells_.push_back(static_cast<std::uint32_t>(idx));
                cell_max_z_[idx] = pt.z;
                acc_h_[idx] = 0.0f;
                acc_v_[idx] = 0.0f;
                acc_cnt_[idx] = 0;
            } else {
                cell_max_z_[idx] = std::max(cell_max_z_[idx], pt.z);
            }
            ++hit_cnt_[idx];
        }

        for (const auto& pt : projected_points_) {
            const std::size_t idx = pt.storage_idx;
            const bool was_valid = is_valid_[idx] > 0.5f;
            const float map_h = elevation_[idx];
            const float map_v = was_valid ? variance_[idx] : init_var_f;
            const float sigma_h = std::sqrt(std::max(map_v, min_var_f));

            if (was_valid && std::abs(pt.z - map_h) > sigma_h * maha_f) {
                variance_[idx] = std::min(variance_[idx] + out_var_f, init_var_f);
                continue;
            }
            if (cfg_.enable_edge_sharpen && hit_cnt_[idx] > cfg_.wall_num_thresh
                && pt.z < cell_max_z_[idx] - 0.04f) {
                continue;
            }

            const float meas_var = std::max(noise_base_f + noise_fac_f * pt.dist2, min_var_f);
            const float eff_h = was_valid ? map_h : pt.z;
            const float denom = std::max(map_v + meas_var, 1e-9f);
            const float post_h = (eff_h * meas_var + pt.z * map_v) / denom;
            const float post_v = std::max((map_v * meas_var) / denom, min_var_f);

            acc_h_[idx] += post_h;
            acc_v_[idx] += post_v;
            ++acc_cnt_[idx];
        }

        for (const std::uint32_t idx_u32 : touched_cells_) {
            const std::size_t idx = idx_u32;
            const int cnt = acc_cnt_[idx];
            hit_cnt_[idx] = 0;
            acc_cnt_[idx] = 0;
            if (cnt <= 0)
                continue;

            const float inv_c = 1.0f / static_cast<float>(cnt);
            const float avg_h = std::clamp(acc_h_[idx] * inv_c, -3.0f, 3.0f);
            const float avg_v = std::clamp(acc_v_[idx] * inv_c, min_var_f, init_var_f);
            if (avg_v > max_var_f) {
                clear_storage_cell(idx);
            } else {
                elevation_[idx] = avg_h;
                variance_[idx] = avg_v;
                is_valid_[idx] = 1.0f;
                time_since_update_[idx] = 0.0f;
                upper_bound_[idx] = avg_h;
                is_upper_bound_[idx] = 0.0f;
            }
        }

        if (cfg_.enable_visibility_cleanup)
            visibility_cleanup(sensor_rel);

        update_normals_and_traversability();
    }

    void visibility_cleanup(const Eigen::Vector3d& sensor_rel) {
        const float ox = static_cast<float>(sensor_rel.x());
        const float oy = static_cast<float>(sensor_rel.y());
        const float oz = static_cast<float>(sensor_rel.z());
        const float res = static_cast<float>(cfg_.resolution_m);
        const float half = static_cast<float>(half_length_);
        const float ray_step = res * 0.70710678f;
        const float grace_s = static_cast<float>(cfg_.cleanup_grace_s);
        const float margin_m = static_cast<float>(cfg_.cleanup_margin_m);
        const float cos_thresh = static_cast<float>(cfg_.cleanup_cos_thresh);
        const float cleanup_step = static_cast<float>(cfg_.cleanup_step);
        const float out_var = static_cast<float>(cfg_.outlier_variance);
        const float init_var = static_cast<float>(cfg_.initial_variance);
        const int rstride = std::max(1, cfg_.ray_stride);

        for (std::size_t i = 0; i < projected_points_.size();
             i += static_cast<std::size_t>(rstride)) {
            const auto& pt = projected_points_[i];
            const float vx = pt.x - ox;
            const float vy = pt.y - oy;
            const float vz = pt.z - oz;
            const float ray_len = std::sqrt(vx * vx + vy * vy + vz * vz);
            if (ray_len < 0.28f)
                continue;
            const float inv_len = 1.0f / ray_len;
            const float dx = vx * inv_len;
            const float dy = vy * inv_len;
            const float dz = vz * inv_len;

            const float s_max = ray_len - 0.16f;
            int last_ix = -1, last_iy = -1;
            for (float s = std::max(0.15f, ray_step); s < s_max; s += ray_step) {
                const float rx = ox + dx * s;
                const float ry = oy + dy * s;
                const float rz = oz + dz * s;
                const int ix = static_cast<int>(std::floor((rx + half) / res));
                const int iy = static_cast<int>(std::floor((ry + half) / res));
                if (ix == last_ix && iy == last_iy)
                    continue;
                last_ix = ix;
                last_iy = iy;
                if (ix <= 0 || ix >= n_ - 1 || iy <= 0 || iy >= n_ - 1)
                    continue;

                const std::size_t idx = storage_index(ix, iy);
                if (is_valid_[idx] < 0.5f) {
                    if (is_upper_bound_[idx] < 0.5f || rz < upper_bound_[idx]) {
                        upper_bound_[idx] = rz;
                        is_upper_bound_[idx] = 1.0f;
                    }
                    continue;
                }
                if (time_since_update_[idx] < grace_s)
                    continue;

                const float pen_thresh = rz + margin_m - std::min(variance_[idx], 1.0f) * 0.02f;
                if (elevation_[idx] > pen_thresh) {
                    const float cos_inc =
                        std::abs(dx * normal_x_[idx] + dy * normal_y_[idx] + dz * normal_z_[idx]);
                    if (cos_inc < cos_thresh)
                        continue;

                    is_valid_[idx] = std::max(0.0f, is_valid_[idx] - cleanup_step);
                    variance_[idx] = std::min(variance_[idx] + out_var, init_var);
                    if (is_upper_bound_[idx] < 0.5f || rz < upper_bound_[idx]) {
                        upper_bound_[idx] = rz;
                        is_upper_bound_[idx] = 1.0f;
                    }
                    if (is_valid_[idx] < 0.5f) {
                        const float kept_ub = upper_bound_[idx];
                        const float kept_is_ub = is_upper_bound_[idx];
                        clear_storage_cell(idx);
                        upper_bound_[idx] = kept_ub;
                        is_upper_bound_[idx] = kept_is_ub;
                    }
                }
            }
        }
    }

    void update_normals_and_traversability() {
        const float inv_res = 1.0f / static_cast<float>(cfg_.resolution_m);
        for (int ix = 0; ix < n_; ++ix) {
            for (int iy = 0; iy < n_; ++iy) {
                const std::size_t idx = storage_index(ix, iy);
                if (is_valid_[idx] <= 0.5f) {
                    normal_x_[idx] = 0.0f;
                    normal_y_[idx] = 0.0f;
                    normal_z_[idx] = 1.0f;
                    traversability_[idx] = 1.0f;
                    continue;
                }
                float dz_dx = 0.0f;
                float dz_dy = 0.0f;
                if (ix + 1 < n_) {
                    const std::size_t idx_x = storage_index(ix + 1, iy);
                    if (is_valid_[idx_x] > 0.5f)
                        dz_dx = (elevation_[idx_x] - elevation_[idx]) * inv_res;
                }
                if (iy + 1 < n_) {
                    const std::size_t idx_y = storage_index(ix, iy + 1);
                    if (is_valid_[idx_y] > 0.5f)
                        dz_dy = (elevation_[idx_y] - elevation_[idx]) * inv_res;
                }
                const float nx = -dz_dx;
                const float ny = -dz_dy;
                const float inv_norm = 1.0f / std::sqrt(nx * nx + ny * ny + 1.0f);
                normal_x_[idx] = nx * inv_norm;
                normal_y_[idx] = ny * inv_norm;
                normal_z_[idx] = inv_norm;
                const float slope = std::hypot(dz_dx, dz_dy);
                traversability_[idx] = std::clamp(1.0f - slope / 0.85f, 0.0f, 1.0f);
            }
        }
    }

    void build_inpainted_layer(
        std::vector<float>& h_out, std::vector<std::uint8_t>& mask_out) const {
        h_out.resize(total_cells_);
        mask_out.resize(total_cells_);
        for (int ix = 0; ix < n_; ++ix) {
            for (int iy = 0; iy < n_; ++iy) {
                const std::size_t log_i = static_cast<std::size_t>(ix * n_ + iy);
                const std::size_t st_i = storage_index(ix, iy);
                h_out[log_i] = elevation_[st_i];
                mask_out[log_i] = is_valid_[st_i] > 0.5f ? 1u : 0u;
            }
        }

        std::vector<float> next_h = h_out;
        std::vector<std::uint8_t> next_m = mask_out;
        for (int iter = 0; iter < cfg_.inpaint_iterations; ++iter) {
            bool any_missing = false;
            for (int ix = 1; ix < n_ - 1; ++ix) {
                for (int iy = 1; iy < n_ - 1; ++iy) {
                    const std::size_t c = static_cast<std::size_t>(ix * n_ + iy);
                    if (mask_out[c]) {
                        next_h[c] = h_out[c];
                        next_m[c] = 1u;
                        continue;
                    }
                    any_missing = true;
                    float min_v = std::numeric_limits<float>::infinity();
                    for (int dx = -1; dx <= 1; ++dx) {
                        for (int dy = -1; dy <= 1; ++dy) {
                            const std::size_t nb =
                                static_cast<std::size_t>((ix + dx) * n_ + (iy + dy));
                            if (mask_out[nb])
                                min_v = std::min(min_v, h_out[nb]);
                        }
                    }
                    if (std::isfinite(min_v)) {
                        next_h[c] = min_v;
                        next_m[c] = 1u;
                    } else {
                        next_h[c] = 0.0f;
                        next_m[c] = 0u;
                    }
                }
            }
            h_out.swap(next_h);
            mask_out.swap(next_m);
            if (!any_missing)
                break;
        }
    }

    [[nodiscard]] SampledCell sample_grid_bilinear(
        double xg, double yg, const std::vector<float>* filled_h,
        const std::vector<std::uint8_t>* filled_mask) const noexcept {
        SampledCell out;
        const double fx = (xg + half_length_) / cfg_.resolution_m - 0.5;
        const double fy = (yg + half_length_) / cfg_.resolution_m - 0.5;
        const int ix0 = static_cast<int>(std::floor(fx));
        const int iy0 = static_cast<int>(std::floor(fy));
        const double wx = fx - static_cast<double>(ix0);
        const double wy = fy - static_cast<double>(iy0);

        double sum_h = 0.0, sum_hw = 0.0;
        double sum_c = 0.0, sum_a = 0.0;
        double sum_ub = 0.0, sum_ubw = 0.0;

        for (int ox = 0; ox <= 1; ++ox) {
            const int ix = ix0 + ox;
            if (ix < 0 || ix >= n_)
                continue;
            const double tx = ox == 0 ? (1.0 - wx) : wx;
            for (int oy = 0; oy <= 1; ++oy) {
                const int iy = iy0 + oy;
                if (iy < 0 || iy >= n_)
                    continue;
                const double w_bi = tx * (oy == 0 ? (1.0 - wy) : wy);
                const std::size_t st = storage_index(ix, iy);
                const double conf = static_cast<double>(cell_confidence(st));

                double h_val = static_cast<double>(elevation_[st]);
                double h_w = conf;
                if (filled_h != nullptr && filled_mask != nullptr) {
                    const std::size_t log_i = static_cast<std::size_t>(ix * n_ + iy);
                    h_val = static_cast<double>((*filled_h)[log_i]);
                    h_w = is_valid_[st] > 0.5f ? std::max(conf, 1e-2)
                                               : ((*filled_mask)[log_i] ? 0.05 : 0.0);
                }

                sum_h += w_bi * h_w * h_val;
                sum_hw += w_bi * h_w;
                sum_c += w_bi * conf;
                sum_a += w_bi * conf * static_cast<double>(time_since_update_[st]);
                if (is_valid_[st] > 0.5f || is_upper_bound_[st] > 0.5f) {
                    sum_ub += w_bi * static_cast<double>(upper_bound_[st]);
                    sum_ubw += w_bi;
                }
            }
        }

        if (sum_hw > 1e-4) {
            out.has_height = true;
            out.height_norm = std::clamp((sum_h / sum_hw) / cfg_.height_scale_m, -2.0, 2.0);
        }
        if (sum_c > 1e-3) {
            out.confidence = std::clamp(sum_c, 0.0, 1.0);
            out.age_norm = std::clamp((sum_a / sum_c) / cfg_.max_age_s, 0.0, 1.0);
        }
        if (sum_ubw > 1e-3) {
            out.upper_bound_norm = std::clamp((sum_ub / sum_ubw) / cfg_.height_scale_m, -2.0, 2.0);
        }
        return out;
    }

    [[nodiscard]] double compute_under_chassis_coverage() const {
        const double cos_y = std::cos(robot_yaw_);
        const double sin_y = std::sin(robot_yaw_);
        const double dx_c = robot_xy_.x() - center_.x();
        const double dy_c = robot_xy_.y() - center_.y();
        int total = 0;
        int known = 0;
        for (double xb = -0.30; xb <= 0.35 + 1e-6; xb += cfg_.local_resolution_m) {
            for (double yb = -0.32; yb <= 0.32 + 1e-6; yb += cfg_.local_resolution_m) {
                ++total;
                const double xg = cos_y * xb - sin_y * yb + dx_c;
                const double yg = sin_y * xb + cos_y * yb + dy_c;
                const auto s = sample_grid_bilinear(xg, yg, nullptr, nullptr);
                if (s.confidence >= 0.25)
                    ++known;
            }
        }
        return total > 0 ? static_cast<double>(known) / static_cast<double>(total) : 0.0;
    }

    ElevationMapConfig cfg_;
    int n_ = 100;
    std::size_t total_cells_ = 10000;
    double half_length_ = 2.0;

    Eigen::Vector3d center_ = Eigen::Vector3d::Zero();
    Eigen::Vector2d robot_xy_ = Eigen::Vector2d::Zero();
    double robot_yaw_ = 0.0;
    int origin_ix_ = 0;
    int origin_iy_ = 0;
    double cumulative_drift_z_ = 0.0;
    std::size_t last_fused_points_ = 0;

    std::vector<float> elevation_;
    std::vector<float> variance_;
    std::vector<float> is_valid_;
    std::vector<float> time_since_update_;
    std::vector<float> upper_bound_;
    std::vector<float> is_upper_bound_;
    std::vector<float> traversability_;
    std::vector<float> normal_x_;
    std::vector<float> normal_y_;
    std::vector<float> normal_z_;

    std::vector<ProjectedPoint> projected_points_;
    std::vector<float> acc_h_;
    std::vector<float> acc_v_;
    std::vector<int> acc_cnt_;
    std::vector<int> hit_cnt_;
    std::vector<float> cell_max_z_;
    std::vector<std::uint32_t> touched_cells_;
};

} // namespace rmcs_elevation_mapping::kernel
