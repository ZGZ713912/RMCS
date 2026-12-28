#pragma once

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <unordered_map>
#include <vector>

#include <eigen3/Eigen/Core>
#include <eigen3/Eigen/Eigenvalues>
#include <eigen3/Eigen/Geometry>
#include <realsense_camera/depth_frame.hpp>

#include "kernel/gimbal_kinematics.hpp"

namespace rmcs_elevation_mapping::kernel {

struct VioConfig {
    bool enabled = true;
    double voxel_size_m = 0.06;
    double submap_radius_m = 4.5;
    double submap_max_age_s = 25.0;
    std::size_t max_submap_voxels = 14000;

    int sample_stride = 12;
    int normal_step_px = 4;
    double min_depth_m = 0.25;
    double max_depth_m = 3.20;
    double max_depth_jump_ratio = 0.10;
    double min_view_cos = 0.22;

    int icp_iterations = 7;
    double coarse_corr_dist_m = 0.18;
    double fine_corr_dist_m = 0.10;
    double min_normal_dot = 0.65;
    double huber_delta_m = 0.03;
    int min_inliers = 35;

    // Prior stiffness (MAP regularization toward IMU yaw + odom/damped motion prior).
    double prior_weight_xy = 2.0;
    double prior_weight_z = 1.5;
    double prior_weight_yaw = 18.0;
    double degeneracy_eigen_thresh = 12.0;
    double degeneracy_reg_gain = 40.0;

    // Velocity damping in standalone handheld mode (0 = zero-velocity prior, 0.7 = smooth coast).
    double handheld_velocity_damping = 0.45;
    double max_step_translation_m = 0.35;
    double max_step_yaw_rad = 0.35;
    double max_vertical_span_m = 2.5;
};

struct VioStatus {
    bool tracking_ok = false;
    bool initialized = false;
    int extracted_points = 0;
    int inliers = 0;
    double rmse_m = 0.0;
    double min_eigenvalue = 0.0;
    bool degenerate_xy = false;
    std::size_t submap_voxels = 0;
    Eigen::Vector3d camera_position = Eigen::Vector3d::Zero();
    double camera_yaw = 0.0;
    Eigen::Vector3d camera_velocity = Eigen::Vector3d::Zero();
};

// Lightweight real-time 4-DoF (x, y, z, yaw) Depth + IMU Local VSLAM Odometry.
// Roll & pitch are locked to the D435i internal IMU gravity vector (zero tilt drift), while
// (x, y, z, yaw) are tracked via Huber-weighted Point-to-Plane Gauss-Newton ICP against a
// short-term rolling 3D voxel surfel submap (~25 s memory) with degeneracy-aware regularization.
class VisualInertialOdometry {
public:
    explicit VisualInertialOdometry(const VioConfig& config = {})
        : cfg_(config) {}

    void reset(
        const Eigen::Vector3d& initial_camera_pos = Eigen::Vector3d(0.0, 0.0, 0.55),
        double initial_camera_yaw = 0.0) {
        submap_.clear();
        trajectory_.clear();
        cam_pos_ = initial_camera_pos;
        cam_yaw_ = wrap_angle_diff(initial_camera_yaw, 0.0);
        cam_vel_.setZero();
        initialized_ = false;
        lost_frames_ = 0;
        elapsed_s_ = 0.0;
        last_prune_s_ = 0.0;
        status_ = VioStatus{};
        status_.camera_position = cam_pos_;
        status_.camera_yaw = cam_yaw_;
        record_trajectory_point(cam_pos_, true);
    }

    [[nodiscard]] const VioStatus& status() const noexcept { return status_; }
    [[nodiscard]] const Eigen::Vector3d& camera_position() const noexcept { return cam_pos_; }
    [[nodiscard]] double camera_yaw() const noexcept { return cam_yaw_; }
    [[nodiscard]] const std::deque<Eigen::Vector3d>& trajectory() const noexcept {
        return trajectory_;
    }

    // Track one depth frame using the gravity-leveled rotation R_leveled_from_optical
    // (derived from camera internal IMU gravity vector) plus incremental motion prior.
    // Returns true if visual-inertial ICP produced a valid update.
    bool track_frame(
        const realsense_camera::DepthFrame& frame,
        const Eigen::Matrix3d& r_leveled_from_optical, double dt_s, double prior_dyaw_rad,
        const Eigen::Vector3d* external_delta_pos_odom = nullptr,
        double external_prior_scale = 1.0) {
        if (!cfg_.enabled || !frame.valid())
            return false;

        const double safe_dt = std::clamp(std::isfinite(dt_s) ? dt_s : 0.033, 0.005, 0.25);
        elapsed_s_ += safe_dt;

        extract_oriented_points(frame, r_leveled_from_optical, frame_points_);
        status_.extracted_points = static_cast<int>(frame_points_.size());

        // Predict pose using IMU yaw increment + external odometry (robot) or damped velocity.
        const double pred_yaw = wrap_angle_diff(cam_yaw_ + prior_dyaw_rad, 0.0);
        Eigen::Vector3d pred_pos = cam_pos_;
        if (external_delta_pos_odom != nullptr && external_delta_pos_odom->allFinite()) {
            pred_pos += *external_delta_pos_odom;
        } else {
            pred_pos += cam_vel_ * (safe_dt * cfg_.handheld_velocity_damping);
        }

        if (!initialized_) {
            cam_pos_ = pred_pos;
            cam_yaw_ = pred_yaw;
            if (static_cast<int>(frame_points_.size()) >= cfg_.min_inliers) {
                insert_points_into_submap(frame_points_, cam_pos_, cam_yaw_);
                initialized_ = true;
                status_.initialized = true;
                status_.tracking_ok = true;
                status_.inliers = static_cast<int>(frame_points_.size());
                status_.submap_voxels = submap_.size();
                status_.camera_position = cam_pos_;
                status_.camera_yaw = cam_yaw_;
                record_trajectory_point(cam_pos_, true);
                return true;
            }
            status_.camera_position = cam_pos_;
            status_.camera_yaw = cam_yaw_;
            return false;
        }

        if (static_cast<int>(frame_points_.size()) < cfg_.min_inliers || submap_.empty()) {
            cam_pos_ = pred_pos;
            cam_yaw_ = pred_yaw;
            cam_vel_ *= 0.5;
            status_.tracking_ok = false;
            status_.inliers = 0;
            status_.camera_position = cam_pos_;
            status_.camera_yaw = cam_yaw_;
            status_.camera_velocity = cam_vel_;
            return false;
        }

        // Solve 4-DoF (x, y, z, yaw) Point-to-Plane Gauss-Newton against local 3D surfel submap.
        Eigen::Vector3d est_pos = pred_pos;
        double est_yaw = pred_yaw;
        int last_inliers = 0;
        double last_rmse = 0.0;
        double min_eig = 0.0;
        bool degen_xy = false;

        const double p_scale = std::max(0.25, external_prior_scale);
        Eigen::Vector4d prior_diag;
        prior_diag << cfg_.prior_weight_xy * p_scale, cfg_.prior_weight_xy * p_scale,
            cfg_.prior_weight_z * p_scale, cfg_.prior_weight_yaw * p_scale;

        const double inv_voxel = 1.0 / std::max(cfg_.voxel_size_m, 0.02);

        for (int iter = 0; iter < cfg_.icp_iterations; ++iter) {
            const double max_dist = (iter < 3) ? cfg_.coarse_corr_dist_m : cfg_.fine_corr_dist_m;
            const double max_dist2 = max_dist * max_dist;
            const double c = std::cos(est_yaw);
            const double s = std::sin(est_yaw);

            Eigen::Matrix4d H = Eigen::Matrix4d::Zero();
            Eigen::Vector4d g = Eigen::Vector4d::Zero();
            int inliers = 0;
            double sq_err_sum = 0.0;

            for (const auto& fp : frame_points_) {
                const Eigen::Vector3d p_rot(
                    c * fp.p_lvl.x() - s * fp.p_lvl.y(), s * fp.p_lvl.x() + c * fp.p_lvl.y(),
                    fp.p_lvl.z());
                const Eigen::Vector3d p_w = p_rot + est_pos;
                const Eigen::Vector3d n_w(
                    c * fp.n_lvl.x() - s * fp.n_lvl.y(), s * fp.n_lvl.x() + c * fp.n_lvl.y(),
                    fp.n_lvl.z());

                const VoxelKey base_key = quantize(p_w, inv_voxel);
                const Surfel* best = nullptr;
                double best_d2 = max_dist2;

                for (int dx = -1; dx <= 1; ++dx) {
                    for (int dy = -1; dy <= 1; ++dy) {
                        for (int dz = -1; dz <= 1; ++dz) {
                            const auto it = submap_.find(
                                VoxelKey{base_key.x + dx, base_key.y + dy, base_key.z + dz});
                            if (it == submap_.end())
                                continue;
                            const Surfel& cand = it->second;
                            const double ndot = n_w.dot(cand.normal);
                            if (ndot < cfg_.min_normal_dot)
                                continue;
                            const double d2 = (p_w - cand.pos).squaredNorm();
                            if (d2 < best_d2) {
                                best_d2 = d2;
                                best = &cand;
                            }
                        }
                    }
                }

                if (best == nullptr)
                    continue;

                const double residual = best->normal.dot(p_w - best->pos);
                const double abs_r = std::abs(residual);
                if (abs_r > max_dist)
                    continue;

                const double huber =
                    abs_r <= cfg_.huber_delta_m ? 1.0 : (cfg_.huber_delta_m / abs_r);
                // Slightly upweight vertical/slanted surfels so horizontal (x, y, yaw) is not
                // overwhelmed when a large flat floor dominates the FOV.
                const double horiz_norm = std::hypot(best->normal.x(), best->normal.y());
                const double geom_boost = 1.0 + 1.5 * horiz_norm;
                const double w = huber * geom_boost * fp.weight;

                Eigen::RowVector4d J;
                J(0) = best->normal.x();
                J(1) = best->normal.y();
                J(2) = best->normal.z();
                J(3) = -best->normal.x() * p_rot.y() + best->normal.y() * p_rot.x();

                H.noalias() += w * (J.transpose() * J);
                g.noalias() += w * J.transpose() * residual;
                sq_err_sum += residual * residual;
                ++inliers;
            }

            last_inliers = inliers;
            last_rmse = inliers > 0 ? std::sqrt(sq_err_sum / static_cast<double>(inliers)) : 0.0;
            if (inliers < cfg_.min_inliers)
                break;

            // Degeneracy-aware MAP regularization: inspect eigenvalues of ICP Hessian H,
            // and pull weak/unconstrained directions (e.g. X/Y on a pure flat floor) toward prior.
            Eigen::SelfAdjointEigenSolver<Eigen::Matrix4d> eig(H);
            Eigen::Matrix4d H_reg = H;
            Eigen::Vector4d delta_from_prior;
            delta_from_prior << (est_pos.x() - pred_pos.x()), (est_pos.y() - pred_pos.y()),
                (est_pos.z() - pred_pos.z()), wrap_angle_diff(est_yaw, pred_yaw);

            Eigen::Vector4d g_reg = g;
            for (int k = 0; k < 4; ++k) {
                H_reg(k, k) += prior_diag(k);
                g_reg(k) += prior_diag(k) * delta_from_prior(k);
            }

            if (eig.info() == Eigen::Success) {
                const Eigen::Vector4d evals = eig.eigenvalues();
                const Eigen::Matrix4d evecs = eig.eigenvectors();
                min_eig = evals.minCoeff();
                degen_xy = (H(0, 0) < cfg_.degeneracy_eigen_thresh)
                        || (H(1, 1) < cfg_.degeneracy_eigen_thresh);
                for (int m = 0; m < 4; ++m) {
                    if (evals(m) < cfg_.degeneracy_eigen_thresh) {
                        const double deficit =
                            (cfg_.degeneracy_eigen_thresh - std::max(0.0, evals(m)))
                            / cfg_.degeneracy_eigen_thresh;
                        const double extra = cfg_.degeneracy_reg_gain * deficit;
                        const Eigen::Vector4d vm = evecs.col(m);
                        H_reg.noalias() += extra * (vm * vm.transpose());
                        g_reg.noalias() += extra * vm * vm.dot(delta_from_prior);
                    }
                }
            }

            const Eigen::Vector4d step = H_reg.ldlt().solve(-g_reg);
            if (!step.allFinite())
                break;

            est_pos.x() += step(0);
            est_pos.y() += step(1);
            est_pos.z() += step(2);
            est_yaw = wrap_angle_diff(est_yaw + step(3), 0.0);

            if (step.head<3>().norm() < 5e-4 && std::abs(step(3)) < 5e-4)
                break;
        }

        const Eigen::Vector3d dp = est_pos - cam_pos_;
        const double dyaw = std::abs(wrap_angle_diff(est_yaw, cam_yaw_));
        const bool step_plausible = last_inliers >= cfg_.min_inliers && est_pos.allFinite()
                                 && dp.norm() <= cfg_.max_step_translation_m
                                 && dyaw <= cfg_.max_step_yaw_rad
                                 && std::abs(est_pos.z()) <= cfg_.max_vertical_span_m;

        if (step_plausible) {
            const Eigen::Vector3d inst_vel = (est_pos - cam_pos_) / safe_dt;
            cam_vel_ = 0.65 * cam_vel_ + 0.35 * inst_vel;
            cam_pos_ = est_pos;
            cam_yaw_ = est_yaw;
            insert_points_into_submap(frame_points_, cam_pos_, cam_yaw_);
            lost_frames_ = 0;
            status_.tracking_ok = true;
        } else {
            cam_pos_ = pred_pos;
            cam_yaw_ = pred_yaw;
            cam_vel_ *= 0.4;
            status_.tracking_ok = false;
            // Self-heal if tracking is lost (e.g. abrupt occlusion or fast flip):
            // re-seed local submap at predicted IMU pose so VIO never stays permanently stuck.
            if (++lost_frames_ >= 12 && static_cast<int>(frame_points_.size()) >= cfg_.min_inliers) {
                submap_.clear();
                insert_points_into_submap(frame_points_, cam_pos_, cam_yaw_);
                lost_frames_ = 0;
            }
        }

        if (elapsed_s_ - last_prune_s_ >= 0.5 || submap_.size() > cfg_.max_submap_voxels) {
            prune_submap();
            last_prune_s_ = elapsed_s_;
        }

        record_trajectory_point(cam_pos_, false);

        status_.initialized = initialized_;
        status_.inliers = last_inliers;
        status_.rmse_m = last_rmse;
        status_.min_eigenvalue = min_eig;
        status_.degenerate_xy = degen_xy;
        status_.submap_voxels = submap_.size();
        status_.camera_position = cam_pos_;
        status_.camera_yaw = cam_yaw_;
        status_.camera_velocity = cam_vel_;
        return status_.tracking_ok;
    }

private:
    struct OrientedPoint {
        Eigen::Vector3d p_lvl;
        Eigen::Vector3d n_lvl;
        double weight = 1.0;
    };

    struct VoxelKey {
        std::int32_t x = 0;
        std::int32_t y = 0;
        std::int32_t z = 0;
        bool operator==(const VoxelKey& o) const noexcept {
            return x == o.x && y == o.y && z == o.z;
        }
    };

    struct VoxelKeyHash {
        std::size_t operator()(const VoxelKey& k) const noexcept {
            const std::uint64_t ux = static_cast<std::uint64_t>(static_cast<std::uint32_t>(k.x));
            const std::uint64_t uy = static_cast<std::uint64_t>(static_cast<std::uint32_t>(k.y));
            const std::uint64_t uz = static_cast<std::uint64_t>(static_cast<std::uint32_t>(k.z));
            return static_cast<std::size_t>(
                (ux * 73856093ULL) ^ (uy * 19349663ULL) ^ (uz * 83492791ULL));
        }
    };

    struct Surfel {
        Eigen::Vector3d pos = Eigen::Vector3d::Zero();
        Eigen::Vector3d normal = Eigen::Vector3d::UnitZ();
        int count = 1;
        double last_seen_s = 0.0;
    };

    [[nodiscard]] static VoxelKey quantize(const Eigen::Vector3d& p, double inv_voxel) noexcept {
        return VoxelKey{
            static_cast<std::int32_t>(std::floor(p.x() * inv_voxel)),
            static_cast<std::int32_t>(std::floor(p.y() * inv_voxel)),
            static_cast<std::int32_t>(std::floor(p.z() * inv_voxel)),
        };
    }

    void extract_oriented_points(
        const realsense_camera::DepthFrame& frame, const Eigen::Matrix3d& r_lvl_from_opt,
        std::vector<OrientedPoint>& out) const {
        out.clear();
        const auto& intr = frame.intrinsics;
        const int w = intr.width;
        const int h = intr.height;
        const int stride = std::max(4, cfg_.sample_stride);
        const int step = std::max(2, cfg_.normal_step_px);
        const double inv_fx = 1.0 / intr.fx;
        const double inv_fy = 1.0 / intr.fy;
        const double dscale = intr.depth_scale_m;

        auto backproject = [&](int u, int v, Eigen::Vector3d& p_out) -> bool {
            const std::uint16_t raw =
                frame.data[static_cast<std::size_t>(v) * static_cast<std::size_t>(w)
                           + static_cast<std::size_t>(u)];
            if (raw == 0)
                return false;
            const double z = static_cast<double>(raw) * dscale;
            if (z < cfg_.min_depth_m || z > cfg_.max_depth_m)
                return false;
            p_out = Eigen::Vector3d(
                (static_cast<double>(u) - intr.cx) * inv_fx * z,
                (static_cast<double>(v) - intr.cy) * inv_fy * z, z);
            return true;
        };

        out.reserve(1024);
        for (int v = step; v < h - step; v += stride) {
            for (int u = step; u < w - step; u += stride) {
                Eigen::Vector3d pc, pl, pr, pu, pd;
                if (!backproject(u, v, pc) || !backproject(u - step, v, pl)
                    || !backproject(u + step, v, pr) || !backproject(u, v - step, pu)
                    || !backproject(u, v + step, pd)) {
                    continue;
                }

                const double jump_lim = cfg_.max_depth_jump_ratio * pc.z();
                if (std::abs(pr.z() - pl.z()) > jump_lim || std::abs(pd.z() - pu.z()) > jump_lim
                    || std::abs(pr.z() - pc.z()) > jump_lim
                    || std::abs(pd.z() - pc.z()) > jump_lim) {
                    continue;
                }

                const Eigen::Vector3d tu = pr - pl;
                const Eigen::Vector3d tv = pd - pu;
                Eigen::Vector3d n_opt = tv.cross(tu);
                const double n_norm = n_opt.norm();
                if (n_norm < 1e-6)
                    continue;
                n_opt /= n_norm;

                // Orient normal toward the camera optical origin.
                const Eigen::Vector3d view_dir = -pc.normalized();
                if (n_opt.dot(view_dir) < 0.0)
                    n_opt = -n_opt;
                const double cos_view = n_opt.dot(view_dir);
                if (cos_view < cfg_.min_view_cos)
                    continue;

                const double dist_w = 1.0 / (1.0 + 0.35 * pc.squaredNorm());
                out.push_back(
                    OrientedPoint{r_lvl_from_opt * pc, (r_lvl_from_opt * n_opt).normalized(),
                                  dist_w * cos_view});
            }
        }
    }

    void insert_points_into_submap(
        const std::vector<OrientedPoint>& pts, const Eigen::Vector3d& pos, double yaw) {
        const double inv_voxel = 1.0 / std::max(cfg_.voxel_size_m, 0.02);
        const double c = std::cos(yaw);
        const double s = std::sin(yaw);

        for (const auto& fp : pts) {
            const Eigen::Vector3d p_w(
                c * fp.p_lvl.x() - s * fp.p_lvl.y() + pos.x(),
                s * fp.p_lvl.x() + c * fp.p_lvl.y() + pos.y(), fp.p_lvl.z() + pos.z());
            const Eigen::Vector3d n_w(
                c * fp.n_lvl.x() - s * fp.n_lvl.y(), s * fp.n_lvl.x() + c * fp.n_lvl.y(),
                fp.n_lvl.z());

            const VoxelKey key = quantize(p_w, inv_voxel);
            auto it = submap_.find(key);
            if (it == submap_.end()) {
                submap_.emplace(key, Surfel{p_w, n_w, 1, elapsed_s_});
            } else {
                Surfel& sf = it->second;
                if (sf.normal.dot(n_w) > 0.45) {
                    const int n = std::min(sf.count, 24);
                    const double alpha = 1.0 / static_cast<double>(n + 1);
                    sf.pos = (1.0 - alpha) * sf.pos + alpha * p_w;
                    sf.normal = ((1.0 - alpha) * sf.normal + alpha * n_w).normalized();
                    sf.count = n + 1;
                    sf.last_seen_s = elapsed_s_;
                } else if (elapsed_s_ - sf.last_seen_s > 1.5) {
                    // Replace stale conflicting surfel (dynamic obstacle moved).
                    sf = Surfel{p_w, n_w, 1, elapsed_s_};
                }
            }
        }
    }

    void prune_submap() {
        const double r2_lim = cfg_.submap_radius_m * cfg_.submap_radius_m;
        for (auto it = submap_.begin(); it != submap_.end();) {
            const double age = elapsed_s_ - it->second.last_seen_s;
            const double dxy2 = (it->second.pos.head<2>() - cam_pos_.head<2>()).squaredNorm();
            if (age > cfg_.submap_max_age_s || dxy2 > r2_lim)
                it = submap_.erase(it);
            else
                ++it;
        }
    }

    void record_trajectory_point(const Eigen::Vector3d& p, bool force) {
        if (force || trajectory_.empty() || (p - trajectory_.back()).norm() >= 0.03) {
            trajectory_.push_back(p);
            while (trajectory_.size() > 240)
                trajectory_.pop_front();
        }
    }

    VioConfig cfg_{};
    std::unordered_map<VoxelKey, Surfel, VoxelKeyHash> submap_;
    std::vector<OrientedPoint> frame_points_;
    std::deque<Eigen::Vector3d> trajectory_;

    Eigen::Vector3d cam_pos_ = Eigen::Vector3d(0.0, 0.0, 0.55);
    double cam_yaw_ = 0.0;
    Eigen::Vector3d cam_vel_ = Eigen::Vector3d::Zero();
    bool initialized_ = false;
    int lost_frames_ = 0;
    double elapsed_s_ = 0.0;
    double last_prune_s_ = 0.0;
    VioStatus status_{};
};

} // namespace rmcs_elevation_mapping::kernel
