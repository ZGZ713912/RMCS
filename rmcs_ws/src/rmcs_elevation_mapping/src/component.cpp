#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdint>
#include <cstring>
#include <memory>
#include <mutex>
#include <stop_token>
#include <string>
#include <thread>
#include <vector>

#include <eigen3/Eigen/Geometry>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp/node.hpp>
#include <realsense_camera/depth_frame.hpp>
#include <rmcs_description/tf_description.hpp>
#include <rmcs_description/wheel_leg.hpp>
#include <rmcs_executor/component.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>

#include "kernel/elevation_map_core.hpp"
#include "kernel/gimbal_kinematics.hpp"
#include "module/visualization/stream_publisher.hpp"

namespace rmcs_elevation_mapping {

class ElevationMapperComponent
    : public rmcs_executor::Component
    , public rclcpp::Node {
public:
    explicit ElevationMapperComponent()
        : Node(
              get_component_name(),
              rclcpp::NodeOptions{}.automatically_declare_parameters_from_overrides(true)) {
        load_parameters();
        map_core_ = std::make_unique<kernel::ElevationMapCore>(map_cfg_);
        stream_pub_ = std::make_unique<visualization::StreamPublisher>(stream_cfg_);

        // Depth camera interfaces from realsense_camera::RealsenseD435iComponent.
        register_input("/perception/depth_camera/frame", depth_frame_);
        register_input("/perception/depth_camera/frame_sequence", camera_frame_sequence_);
        register_input("/perception/depth_camera/healthy", camera_healthy_);
        register_input("/perception/depth_camera/imu/quaternion", camera_imu_quaternion_, false);
        register_input("/perception/depth_camera/imu/angular_velocity", camera_imu_gyro_, false);

        // RMCS TF & optional wheel-leg / gimbal robot interfaces.
        register_input("/tf", tf_, false);
        register_input("/wheel_leg/imu/quaternion", chassis_imu_quaternion_, false);
        register_input("/wheel_leg/imu/angular_velocity", chassis_imu_gyro_, false);
        register_input("/wheel_leg/state/position", wheel_leg_position_, false);
        register_input("/wheel_leg/state/velocity", wheel_leg_velocity_, false);
        register_input("/wheel_leg/state/gravity", wheel_leg_gravity_, false);
        register_input("/gimbal/yaw/angle", gimbal_yaw_angle_, false);
        register_input("/gimbal/pitch/angle", gimbal_pitch_angle_, false);
        register_input("/chassis/reset_count", reset_count_, false);
        register_input("/predefined/update_rate", update_rate_, false);

        const std::size_t local_dim =
            static_cast<std::size_t>(4 * map_cfg_.local_nx() * map_cfg_.local_ny());
        const std::size_t profile_dim = static_cast<std::size_t>(2 * map_cfg_.profile_points() * 3);

        register_output(
            "/wheel_leg/perception/elevation_map", local_patch_output_,
            std::vector<double>(local_dim, 0.0));
        register_output(
            "/wheel_leg/perception/wheel_profiles", wheel_profiles_output_,
            std::vector<double>(profile_dim, 0.0));
        register_output("/wheel_leg/perception/elevation_valid", elevation_valid_, false);
        register_output(
            "/wheel_leg/perception/under_chassis_coverage", under_chassis_coverage_, 0.0);
        register_output(
            "/wheel_leg/perception/frame_sequence", map_frame_sequence_, std::size_t{0});

        if (publish_ros_topics_) {
            elevation_cloud_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
                "/wheel_leg/perception/elevation_cloud", rclcpp::SensorDataQoS());
            local_patch_cloud_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(
                "/wheel_leg/perception/local_patch_cloud", rclcpp::SensorDataQoS());
            elevation_grid_pub_ = create_publisher<nav_msgs::msg::OccupancyGrid>(
                "/wheel_leg/perception/elevation_grid", rclcpp::SensorDataQoS());
        }

        worker_thread_ =
            std::jthread{[this](const std::stop_token& stop_token) { worker_loop(stop_token); }};
    }

    ~ElevationMapperComponent() override {
        if (worker_thread_.joinable()) {
            worker_thread_.request_stop();
            work_cv_.notify_all();
            worker_thread_.join();
        }
    }

    void before_updating() override {
        if (update_rate_.ready() && std::isfinite(*update_rate_) && *update_rate_ > 0.0)
            nominal_dt_ = 1.0 / *update_rate_;
        start_time_ = std::chrono::steady_clock::now();
        last_update_time_ = start_time_;
    }

    void update() override {
        if (reset_count_.ready() && *reset_count_ != last_reset_count_) {
            last_reset_count_ = *reset_count_;
            reset_all_state();
        }

        const auto now = std::chrono::steady_clock::now();
        double dt = std::chrono::duration<double>(now - last_update_time_).count();
        if (!std::isfinite(dt) || dt <= 0.0 || dt > 0.1)
            dt = nominal_dt_;
        last_update_time_ = now;
        const double elapsed_s = std::chrono::duration<double>(now - start_time_).count();

        const kernel::PoseSnapshot pose = advance_pose_and_odometry(now, dt, elapsed_s);
        pose_history_.push(pose);

        const bool cam_healthy = camera_healthy_.ready() && *camera_healthy_;
        const std::uint64_t cam_seq = camera_frame_sequence_.ready() ? *camera_frame_sequence_ : 0;
        const realsense_camera::DepthFrameConstPtr frame =
            depth_frame_.ready() ? *depth_frame_ : nullptr;
        const bool has_new_frame =
            cam_healthy && frame != nullptr && cam_seq != 0 && cam_seq != last_submitted_cam_seq_;

        if (has_new_frame || (++ticks_since_motion_notify_ >= motion_notify_divisor_)) {
            ticks_since_motion_notify_ = 0;
            {
                const std::scoped_lock lock{work_mutex_};
                latest_pose_for_worker_ = pose;
                latest_camera_healthy_ = cam_healthy;
                if (has_new_frame) {
                    pending_frame_ = frame;
                    last_submitted_cam_seq_ = cam_seq;
                }
                work_pending_ = true;
            }
            work_cv_.notify_one();
        }

        const std::unique_lock out_lock{output_mutex_, std::try_to_lock};
        if (out_lock.owns_lock() && published_sequence_ != last_copied_sequence_) {
            if (published_local_patch_.size() == local_patch_output_->size())
                *local_patch_output_ = published_local_patch_;
            if (published_wheel_profiles_.size() == wheel_profiles_output_->size())
                *wheel_profiles_output_ = published_wheel_profiles_;
            *elevation_valid_ = published_valid_;
            *under_chassis_coverage_ = published_coverage_;
            *map_frame_sequence_ = published_sequence_;
            last_copied_sequence_ = published_sequence_;
        }
    }

private:
    void load_parameters() {
        auto vec3_param = [this](const std::string& name, const Eigen::Vector3d& fallback) {
            const auto v = get_parameter_or<std::vector<double>>(
                name, {fallback.x(), fallback.y(), fallback.z()});
            if (v.size() == 3 && std::isfinite(v[0]) && std::isfinite(v[1]) && std::isfinite(v[2]))
                return Eigen::Vector3d{v[0], v[1], v[2]};
            return fallback;
        };

        extrinsics_.gimbal_yaw_origin_m =
            vec3_param("gimbal_yaw_origin_m", extrinsics_.gimbal_yaw_origin_m);
        extrinsics_.gimbal_pitch_offset_m =
            vec3_param("gimbal_pitch_offset_m", extrinsics_.gimbal_pitch_offset_m);
        extrinsics_.camera_in_pitch_m =
            vec3_param("camera_in_pitch_m", extrinsics_.camera_in_pitch_m);
        extrinsics_.camera_pitch_down_deg =
            get_parameter_or<double>("camera_pitch_down_deg", extrinsics_.camera_pitch_down_deg);
        extrinsics_.camera_roll_deg =
            get_parameter_or<double>("camera_roll_deg", extrinsics_.camera_roll_deg);
        extrinsics_.camera_yaw_deg =
            get_parameter_or<double>("camera_yaw_deg", extrinsics_.camera_yaw_deg);
        extrinsics_.yaw_sign = get_parameter_or<double>("gimbal_yaw_sign", extrinsics_.yaw_sign);
        extrinsics_.pitch_sign =
            get_parameter_or<double>("gimbal_pitch_sign", extrinsics_.pitch_sign);
        extrinsics_.nominal_base_height_m =
            get_parameter_or<double>("nominal_base_height_m", extrinsics_.nominal_base_height_m);

        map_cfg_.map_length_m = get_parameter_or<double>("map_length_m", map_cfg_.map_length_m);
        map_cfg_.resolution_m = get_parameter_or<double>("resolution_m", map_cfg_.resolution_m);
        map_cfg_.sensor_noise_base_m2 =
            get_parameter_or<double>("sensor_noise_base_m2", map_cfg_.sensor_noise_base_m2);
        map_cfg_.sensor_noise_factor =
            get_parameter_or<double>("sensor_noise_factor", map_cfg_.sensor_noise_factor);
        map_cfg_.mahalanobis_thresh =
            get_parameter_or<double>("mahalanobis_thresh", map_cfg_.mahalanobis_thresh);
        map_cfg_.outlier_variance =
            get_parameter_or<double>("outlier_variance", map_cfg_.outlier_variance);
        map_cfg_.max_variance = get_parameter_or<double>("max_variance", map_cfg_.max_variance);
        map_cfg_.wall_num_thresh = static_cast<int>(
            get_parameter_or<std::int64_t>("wall_num_thresh", map_cfg_.wall_num_thresh));
        map_cfg_.enable_edge_sharpen =
            get_parameter_or<bool>("enable_edge_sharpen", map_cfg_.enable_edge_sharpen);
        map_cfg_.min_valid_distance_m =
            get_parameter_or<double>("min_valid_distance_m", map_cfg_.min_valid_distance_m);
        map_cfg_.max_valid_distance_m =
            get_parameter_or<double>("max_valid_distance_m", map_cfg_.max_valid_distance_m);
        map_cfg_.max_height_above_sensor_m = get_parameter_or<double>(
            "max_height_above_sensor_m", map_cfg_.max_height_above_sensor_m);
        map_cfg_.enable_self_filter =
            get_parameter_or<bool>("enable_self_filter", map_cfg_.enable_self_filter);
        map_cfg_.enable_drift_compensation =
            get_parameter_or<bool>("enable_drift_compensation", map_cfg_.enable_drift_compensation);
        map_cfg_.drift_compensation_alpha =
            get_parameter_or<double>("drift_compensation_alpha", map_cfg_.drift_compensation_alpha);
        map_cfg_.max_drift_m = get_parameter_or<double>("max_drift_m", map_cfg_.max_drift_m);
        map_cfg_.enable_visibility_cleanup =
            get_parameter_or<bool>("enable_visibility_cleanup", map_cfg_.enable_visibility_cleanup);
        map_cfg_.ray_stride =
            static_cast<int>(get_parameter_or<std::int64_t>("ray_stride", map_cfg_.ray_stride));
        map_cfg_.time_variance_per_s =
            get_parameter_or<double>("time_variance_per_s", map_cfg_.time_variance_per_s);
        map_cfg_.blind_zone_variance_scale = get_parameter_or<double>(
            "blind_zone_variance_scale", map_cfg_.blind_zone_variance_scale);
        map_cfg_.blind_zone_radius_m =
            get_parameter_or<double>("blind_zone_radius_m", map_cfg_.blind_zone_radius_m);
        map_cfg_.max_age_s = get_parameter_or<double>("max_age_s", map_cfg_.max_age_s);
        map_cfg_.confidence_variance_scale = get_parameter_or<double>(
            "confidence_variance_scale", map_cfg_.confidence_variance_scale);
        map_cfg_.pixel_stride =
            static_cast<int>(get_parameter_or<std::int64_t>("pixel_stride", map_cfg_.pixel_stride));
        map_cfg_.inpaint_iterations = static_cast<int>(
            get_parameter_or<std::int64_t>("inpaint_iterations", map_cfg_.inpaint_iterations));
        map_cfg_.local_x_min_m = get_parameter_or<double>("local_x_min_m", map_cfg_.local_x_min_m);
        map_cfg_.local_x_max_m = get_parameter_or<double>("local_x_max_m", map_cfg_.local_x_max_m);
        map_cfg_.local_y_min_m = get_parameter_or<double>("local_y_min_m", map_cfg_.local_y_min_m);
        map_cfg_.local_y_max_m = get_parameter_or<double>("local_y_max_m", map_cfg_.local_y_max_m);
        map_cfg_.local_resolution_m =
            get_parameter_or<double>("local_resolution_m", map_cfg_.local_resolution_m);

        wheel_radius_m_ = get_parameter_or<double>("wheel_radius_m", 0.06);
        use_tf_gimbal_ = get_parameter_or<bool>("use_tf_gimbal", true);
        use_camera_imu_fallback_ = get_parameter_or<bool>("use_camera_imu_fallback", true);
        seed_under_chassis_on_reset_ = get_parameter_or<bool>("seed_under_chassis_on_reset", false);

        bench_gimbal_yaw_amp_rad_ = get_parameter_or<double>("bench_gimbal_yaw_amp_rad", 0.0);
        bench_gimbal_yaw_freq_hz_ = get_parameter_or<double>("bench_gimbal_yaw_freq_hz", 0.25);
        bench_gimbal_pitch_amp_rad_ = get_parameter_or<double>("bench_gimbal_pitch_amp_rad", 0.0);
        bench_gimbal_pitch_freq_hz_ = get_parameter_or<double>("bench_gimbal_pitch_freq_hz", 0.20);
        bench_linear_vx_m_s_ = get_parameter_or<double>("bench_linear_vx_m_s", 0.0);
        bench_chassis_yaw_rate_rad_s_ =
            get_parameter_or<double>("bench_chassis_yaw_rate_rad_s", 0.0);

        publish_ros_topics_ = get_parameter_or<bool>("publish_ros_topics", true);
        ros_publish_hz_ = get_parameter_or<double>("ros_publish_hz", 10.0);
        log_stats_interval_s_ = get_parameter_or<double>("log_stats_interval_s", 2.0);
        odom_frame_id_ = get_parameter_or<std::string>("odom_frame_id", "odom");
        base_frame_id_ = get_parameter_or<std::string>("base_frame_id", "base_link");

        // Web visualization & streaming parameters (matching rmcs_auto_aim_v2 style).
        stream_cfg_.enabled = get_parameter_or<bool>("enable_web_stream", true);
        stream_cfg_.ipc_dir =
            get_parameter_or<std::string>("stream_ipc_dir", "/tmp/rmcs_elevation");
        stream_cfg_.publish_hz = get_parameter_or<double>("web_stream_hz", 15.0);
        stream_cfg_.jpeg_quality =
            static_cast<int>(get_parameter_or<std::int64_t>("web_stream_jpeg_quality", 82));
        stream_cfg_.depth_vis_min_m = map_cfg_.min_valid_distance_m;
        stream_cfg_.depth_vis_max_m = map_cfg_.max_valid_distance_m;
        stream_cfg_.elevation_vis_min_m = get_parameter_or<double>("elevation_vis_min_m", -0.65);
        stream_cfg_.elevation_vis_max_m = get_parameter_or<double>("elevation_vis_max_m", 0.45);
        stream_cfg_.camera_hfov_deg = get_parameter_or<double>("camera_hfov_deg", 87.0);
        stream_cfg_.enable_rtp_stream = get_parameter_or<bool>("enable_rtp_stream", false);
        stream_cfg_.rtp_host = get_parameter_or<std::string>("rtp_host", "127.0.0.1");
        stream_cfg_.rtp_port = static_cast<int>(get_parameter_or<std::int64_t>("rtp_port", 5002));
        stream_cfg_.rtp_fps = static_cast<int>(get_parameter_or<std::int64_t>("rtp_fps", 15));
    }

    void reset_all_state() {
        odom_xy_.setZero();
        odom_yaw_ = 0.0;
        last_submitted_cam_seq_ = 0;
        pose_history_.clear();

        {
            const std::scoped_lock lock{work_mutex_};
            pending_frame_.reset();
            reset_worker_requested_ = true;
            work_pending_ = true;
        }
        work_cv_.notify_one();

        {
            const std::scoped_lock lock{output_mutex_};
            std::fill(published_local_patch_.begin(), published_local_patch_.end(), 0.0);
            std::fill(published_wheel_profiles_.begin(), published_wheel_profiles_.end(), 0.0);
            published_valid_ = false;
            published_coverage_ = 0.0;
            published_sequence_ = 0;
            last_copied_sequence_ = 0;
        }
        std::fill(local_patch_output_->begin(), local_patch_output_->end(), 0.0);
        std::fill(wheel_profiles_output_->begin(), wheel_profiles_output_->end(), 0.0);
        *elevation_valid_ = false;
        *under_chassis_coverage_ = 0.0;
        *map_frame_sequence_ = 0;
    }

    kernel::PoseSnapshot advance_pose_and_odometry(
        std::chrono::steady_clock::time_point now, double dt, double elapsed_s) {
        kernel::PoseSnapshot snap;
        snap.timestamp = now;

        const bool has_chassis_imu = chassis_imu_quaternion_.ready() && chassis_imu_gyro_.ready();
        const bool has_camera_imu = camera_imu_quaternion_.ready() && camera_imu_gyro_.ready();
        using_camera_imu_direct_ = !has_chassis_imu && use_camera_imu_fallback_ && has_camera_imu;

        Eigen::Vector3d gyro_body = Eigen::Vector3d::Zero();
        if (has_chassis_imu) {
            snap.body_orientation = *chassis_imu_quaternion_;
            gyro_body = *chassis_imu_gyro_;
        } else if (using_camera_imu_direct_) {
            snap.body_orientation = *camera_imu_quaternion_;
            gyro_body = *camera_imu_gyro_;
        } else {
            snap.body_orientation = Eigen::Quaterniond::Identity();
        }

        double yaw_rate = bench_chassis_yaw_rate_rad_s_;
        if (has_chassis_imu) {
            const Eigen::Vector3d up_body =
                snap.body_orientation.conjugate() * Eigen::Vector3d::UnitZ();
            yaw_rate = up_body.dot(gyro_body);
        } else if (using_camera_imu_direct_ && std::abs(bench_chassis_yaw_rate_rad_s_) < 1e-6) {
            const Eigen::Vector3d up_cam =
                snap.body_orientation.conjugate() * Eigen::Vector3d::UnitZ();
            yaw_rate = up_cam.dot(gyro_body);
        }

        double vx_body = bench_linear_vx_m_s_;
        if (wheel_leg_velocity_.ready()) {
            const auto& dq = *wheel_leg_velocity_;
            if (std::isfinite(dq[4]) && std::isfinite(dq[5]))
                vx_body = 0.5 * (dq[4] - dq[5]) * wheel_radius_m_;
        }

        const double mid_yaw = odom_yaw_ + 0.5 * yaw_rate * dt;
        odom_xy_.x() += vx_body * std::cos(mid_yaw) * dt;
        odom_xy_.y() += vx_body * std::sin(mid_yaw) * dt;
        odom_yaw_ =
            std::atan2(std::sin(odom_yaw_ + yaw_rate * dt), std::cos(odom_yaw_ + yaw_rate * dt));

        snap.odom_position =
            Eigen::Vector3d{odom_xy_.x(), odom_xy_.y(), extrinsics_.nominal_base_height_m};
        snap.odom_yaw = odom_yaw_;

        // Extract BaseLink <- PitchLink directly from RMCS /tf when available.
        if (use_tf_gimbal_ && tf_.ready()) {
            snap.has_tf_pitch_in_base = kernel::extract_pitch_in_base_from_tf(
                *tf_, snap.pitch_in_base_rot, snap.pitch_in_base_pos);
        }

        constexpr double kTwoPi = 2.0 * 3.14159265358979323846;
        if (gimbal_yaw_angle_.ready()) {
            snap.gimbal_yaw = *gimbal_yaw_angle_;
        } else if (snap.has_tf_pitch_in_base) {
            const Eigen::Vector3d fwd = snap.pitch_in_base_rot * Eigen::Vector3d::UnitX();
            snap.gimbal_yaw = std::atan2(fwd.y(), fwd.x());
        } else if (std::abs(bench_gimbal_yaw_amp_rad_) > 1e-6) {
            snap.gimbal_yaw = bench_gimbal_yaw_amp_rad_
                            * std::sin(kTwoPi * bench_gimbal_yaw_freq_hz_ * elapsed_s);
        }

        if (gimbal_pitch_angle_.ready()) {
            snap.gimbal_pitch = *gimbal_pitch_angle_;
        } else if (snap.has_tf_pitch_in_base) {
            const Eigen::Vector3d fwd = snap.pitch_in_base_rot * Eigen::Vector3d::UnitX();
            snap.gimbal_pitch = std::atan2(-fwd.z(), std::hypot(fwd.x(), fwd.y()));
        } else if (std::abs(bench_gimbal_pitch_amp_rad_) > 1e-6) {
            snap.gimbal_pitch = bench_gimbal_pitch_amp_rad_
                              * std::sin(kTwoPi * bench_gimbal_pitch_freq_hz_ * elapsed_s);
        }

        snap.valid = true;
        return snap;
    }

    void worker_loop(const std::stop_token& stop_token) {
        auto last_motion_time = std::chrono::steady_clock::now();
        auto last_ros_pub_time = last_motion_time;
        auto last_web_pub_time = last_motion_time;
        auto last_log_time = last_motion_time;
        auto last_depth_time = last_motion_time;

        std::vector<double> scratch_patch;
        std::vector<double> scratch_profiles;
        std::vector<kernel::ElevationPointCloudItem> scratch_cloud;
        std::vector<std::int8_t> scratch_grid;
        kernel::DenseGridSnapshot dense_snapshot;
        realsense_camera::DepthFrameConstPtr last_valid_frame;
        kernel::CameraPoseInOdom last_cam_pose{};
        double depth_fps_ema = 0.0;
        double map_fps_ema = 0.0;
        double last_valid_pixel_ratio = 0.0;
        std::size_t local_seq = 0;

        while (!stop_token.stop_requested()) {
            realsense_camera::DepthFrameConstPtr frame;
            kernel::PoseSnapshot current_pose;
            bool cam_healthy = false;
            bool do_reset = false;
            {
                std::unique_lock lock{work_mutex_};
                work_cv_.wait_for(lock, std::chrono::milliseconds(50), [&] {
                    return work_pending_ || stop_token.stop_requested();
                });
                if (stop_token.stop_requested())
                    break;
                if (!work_pending_)
                    continue;
                frame = std::move(pending_frame_);
                current_pose = latest_pose_for_worker_;
                cam_healthy = latest_camera_healthy_;
                do_reset = reset_worker_requested_;
                reset_worker_requested_ = false;
                work_pending_ = false;
            }

            if (stream_pub_ && stream_pub_->poll_reset_request())
                do_reset = true;

            const auto now = std::chrono::steady_clock::now();
            if (do_reset) {
                map_core_->reset(
                    current_pose.valid
                        ? current_pose.odom_position
                        : Eigen::Vector3d{0.0, 0.0, extrinsics_.nominal_base_height_m},
                    current_pose.valid ? current_pose.odom_yaw : 0.0, seed_under_chassis_on_reset_,
                    -extrinsics_.nominal_base_height_m);
                local_seq = 0;
                last_motion_time = now;
                continue;
            }

            if (!current_pose.valid)
                continue;

            const double dt = std::clamp(
                std::chrono::duration<double>(now - last_motion_time).count(), 0.0, 0.25);
            last_motion_time = now;
            if (dt > 1e-4)
                map_fps_ema = map_fps_ema > 0.0 ? (0.9 * map_fps_ema + 0.1 / dt) : (1.0 / dt);

            map_core_->move_to(current_pose.odom_position, current_pose.odom_yaw, dt);

            if (frame && frame->valid()) {
                const double depth_dt =
                    std::chrono::duration<double>(now - last_depth_time).count();
                last_depth_time = now;
                if (depth_dt > 1e-4 && depth_dt < 1.0)
                    depth_fps_ema = depth_fps_ema > 0.0 ? (0.85 * depth_fps_ema + 0.15 / depth_dt)
                                                        : (1.0 / depth_dt);

                std::size_t valid_px = 0;
                for (std::size_t i = 0; i < frame->data.size(); i += 8) {
                    if (frame->data[i] > 0)
                        ++valid_px;
                }
                last_valid_pixel_ratio = frame->data.empty()
                                           ? 0.0
                                           : static_cast<double>(valid_px * 8)
                                                 / static_cast<double>(frame->data.size());

                const auto exp_pose =
                    pose_history_.lookup(frame->exposure_time).value_or(current_pose);
                last_cam_pose = kernel::compute_camera_pose_in_odom(
                    exp_pose, extrinsics_, using_camera_imu_direct_);
                map_core_->update_from_depth(*frame, last_cam_pose, &exp_pose);
                last_valid_frame = frame;
            } else {
                last_cam_pose = kernel::compute_camera_pose_in_odom(
                    current_pose, extrinsics_, using_camera_imu_direct_);
            }

            map_core_->sample_local_patch(scratch_patch, true);
            map_core_->sample_wheel_profiles(scratch_profiles, true);
            const auto stats = map_core_->statistics();
            ++local_seq;

            {
                const std::scoped_lock lock{output_mutex_};
                published_local_patch_ = scratch_patch;
                published_wheel_profiles_ = scratch_profiles;
                published_valid_ = stats.valid_cells > 0;
                published_coverage_ = stats.under_chassis_coverage;
                published_sequence_ = local_seq;
            }

            if (stream_pub_ && stream_cfg_.enabled
                && std::chrono::duration<double>(now - last_web_pub_time).count()
                       >= 1.0 / std::max(stream_cfg_.publish_hz, 0.5)) {
                last_web_pub_time = now;
                map_core_->extract_dense_snapshot(dense_snapshot);
                visualization::StreamTelemetry tel;
                tel.frame_sequence = local_seq;
                tel.depth_fps = depth_fps_ema;
                tel.map_fps = map_fps_ema;
                tel.valid_pixel_ratio = std::clamp(last_valid_pixel_ratio, 0.0, 1.0);
                tel.camera_healthy = cam_healthy;
                tel.using_tf = current_pose.has_tf_pitch_in_base;
                tel.using_camera_imu = using_camera_imu_direct_;
                const Eigen::Vector3d up_b =
                    current_pose.body_orientation.conjugate() * Eigen::Vector3d::UnitZ();
                constexpr double kRad2Deg = 180.0 / 3.14159265358979323846;
                tel.imu_pitch_deg = std::atan2(-up_b.x(), up_b.z()) * kRad2Deg;
                tel.imu_roll_deg = std::atan2(up_b.y(), up_b.z()) * kRad2Deg;
                tel.gimbal_yaw_rad = current_pose.gimbal_yaw;
                tel.gimbal_pitch_rad = current_pose.gimbal_pitch;
                tel.odom_x_m = current_pose.odom_position.x();
                tel.odom_y_m = current_pose.odom_position.y();
                tel.odom_yaw_rad = current_pose.odom_yaw;
                tel.base_z_m = current_pose.odom_position.z();
                tel.camera_look_yaw_odom = last_cam_pose.look_yaw_odom;
                tel.camera_look_pitch_down_rad = last_cam_pose.look_pitch_down_rad;
                tel.stats = stats;

                stream_pub_->publish(
                    last_valid_frame.get(), dense_snapshot, scratch_profiles,
                    map_cfg_.profile_points(), map_cfg_.profile_x_min_m, map_cfg_.profile_step_m,
                    map_cfg_.height_scale_m, map_cfg_.blind_zone_radius_m, tel);
            }

            if (publish_ros_topics_
                && std::chrono::duration<double>(now - last_ros_pub_time).count()
                       >= 1.0 / std::max(ros_publish_hz_, 0.5)) {
                last_ros_pub_time = now;
                publish_ros_visualizations(scratch_cloud, scratch_grid);
            }

            if (log_stats_interval_s_ > 0.0
                && std::chrono::duration<double>(now - last_log_time).count()
                       >= log_stats_interval_s_) {
                last_log_time = now;
                RCLCPP_INFO(
                    get_logger(),
                    "ElevationMap: valid_cells=%zu/%zu fused_pts=%zu under_chassis_cov=%.1f%% "
                    "z_rel=[%.3f, %.3f]m drift_z=%.4fm gimbal=(%.2f, %.2f)rad tf=%s",
                    stats.valid_cells, stats.total_cells, stats.fused_points_last_frame,
                    100.0 * stats.under_chassis_coverage, stats.min_elevation_m,
                    stats.max_elevation_m, stats.cumulative_drift_z_m, current_pose.gimbal_yaw,
                    current_pose.gimbal_pitch, current_pose.has_tf_pitch_in_base ? "on" : "off");
            }
        }
    }

    void publish_ros_visualizations(
        std::vector<kernel::ElevationPointCloudItem>& cloud_buf,
        std::vector<std::int8_t>& grid_buf) {
        const auto stamp = get_clock()->now();
        if (elevation_cloud_pub_) {
            map_core_->extract_point_cloud(cloud_buf);
            elevation_cloud_pub_->publish(build_pointcloud2(cloud_buf, odom_frame_id_, stamp));
        }
        if (local_patch_cloud_pub_) {
            map_core_->extract_local_patch_cloud(cloud_buf, true);
            local_patch_cloud_pub_->publish(build_pointcloud2(cloud_buf, base_frame_id_, stamp));
        }
        if (elevation_grid_pub_) {
            map_core_->extract_occupancy_grid(grid_buf);
            nav_msgs::msg::OccupancyGrid grid_msg;
            grid_msg.header.stamp = stamp;
            grid_msg.header.frame_id = odom_frame_id_;
            grid_msg.info.resolution = static_cast<float>(map_cfg_.resolution_m);
            grid_msg.info.width = static_cast<std::uint32_t>(map_core_->cell_n());
            grid_msg.info.height = static_cast<std::uint32_t>(map_core_->cell_n());
            const double half =
                0.5 * static_cast<double>(map_core_->cell_n()) * map_cfg_.resolution_m;
            grid_msg.info.origin.position.x = map_core_->center().x() - half;
            grid_msg.info.origin.position.y = map_core_->center().y() - half;
            grid_msg.info.origin.position.z = map_core_->center().z();
            grid_msg.info.origin.orientation.w = 1.0;
            grid_msg.data = grid_buf;
            elevation_grid_pub_->publish(std::move(grid_msg));
        }
    }

    static sensor_msgs::msg::PointCloud2 build_pointcloud2(
        const std::vector<kernel::ElevationPointCloudItem>& items, const std::string& frame_id,
        const rclcpp::Time& stamp) {
        sensor_msgs::msg::PointCloud2 msg;
        msg.header.stamp = stamp;
        msg.header.frame_id = frame_id;
        msg.height = 1;
        msg.width = static_cast<std::uint32_t>(items.size());
        msg.is_bigendian = false;
        msg.is_dense = true;

        auto make_field = [](const std::string& name, std::uint32_t offset) {
            sensor_msgs::msg::PointField f;
            f.name = name;
            f.offset = offset;
            f.datatype = sensor_msgs::msg::PointField::FLOAT32;
            f.count = 1;
            return f;
        };
        msg.fields = {
            make_field("x", 0),          make_field("y", 4),         make_field("z", 8),
            make_field("intensity", 12), make_field("variance", 16), make_field("age", 20),
        };
        msg.point_step = 24;
        msg.row_step = msg.point_step * msg.width;
        msg.data.resize(msg.row_step);
        for (std::size_t i = 0; i < items.size(); ++i) {
            const float vals[6] = {
                items[i].x,          items[i].y,        items[i].z,
                items[i].confidence, items[i].variance, items[i].age_s,
            };
            std::memcpy(msg.data.data() + i * 24, vals, sizeof(vals));
        }
        return msg;
    }

    InputInterface<realsense_camera::DepthFrameConstPtr> depth_frame_;
    InputInterface<std::uint64_t> camera_frame_sequence_;
    InputInterface<bool> camera_healthy_;
    InputInterface<Eigen::Quaterniond> camera_imu_quaternion_;
    InputInterface<Eigen::Vector3d> camera_imu_gyro_;

    InputInterface<rmcs_description::Tf> tf_;
    InputInterface<Eigen::Quaterniond> chassis_imu_quaternion_;
    InputInterface<Eigen::Vector3d> chassis_imu_gyro_;
    InputInterface<rmcs_description::wheel_leg::JointVector> wheel_leg_position_;
    InputInterface<rmcs_description::wheel_leg::JointVector> wheel_leg_velocity_;
    InputInterface<Eigen::Vector3d> wheel_leg_gravity_;
    InputInterface<double> gimbal_yaw_angle_;
    InputInterface<double> gimbal_pitch_angle_;
    InputInterface<std::size_t> reset_count_;
    InputInterface<double> update_rate_;

    OutputInterface<std::vector<double>> local_patch_output_;
    OutputInterface<std::vector<double>> wheel_profiles_output_;
    OutputInterface<bool> elevation_valid_;
    OutputInterface<double> under_chassis_coverage_;
    OutputInterface<std::size_t> map_frame_sequence_;

    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr elevation_cloud_pub_;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr local_patch_cloud_pub_;
    rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr elevation_grid_pub_;

    kernel::GimbalExtrinsicsConfig extrinsics_{};
    kernel::ElevationMapConfig map_cfg_{};
    visualization::StreamConfig stream_cfg_{};
    std::unique_ptr<kernel::ElevationMapCore> map_core_;
    std::unique_ptr<visualization::StreamPublisher> stream_pub_;
    kernel::PoseHistoryBuffer pose_history_{2048};

    double wheel_radius_m_ = 0.06;
    bool use_tf_gimbal_ = true;
    bool use_camera_imu_fallback_ = true;
    bool seed_under_chassis_on_reset_ = false;
    bool using_camera_imu_direct_ = false;

    double bench_gimbal_yaw_amp_rad_ = 0.0;
    double bench_gimbal_yaw_freq_hz_ = 0.25;
    double bench_gimbal_pitch_amp_rad_ = 0.0;
    double bench_gimbal_pitch_freq_hz_ = 0.20;
    double bench_linear_vx_m_s_ = 0.0;
    double bench_chassis_yaw_rate_rad_s_ = 0.0;

    bool publish_ros_topics_ = true;
    double ros_publish_hz_ = 10.0;
    double log_stats_interval_s_ = 2.0;
    std::string odom_frame_id_ = "odom";
    std::string base_frame_id_ = "base_link";

    double nominal_dt_ = 0.001;
    std::chrono::steady_clock::time_point start_time_{};
    std::chrono::steady_clock::time_point last_update_time_{};
    Eigen::Vector2d odom_xy_ = Eigen::Vector2d::Zero();
    double odom_yaw_ = 0.0;
    std::size_t last_reset_count_ = 0;
    std::uint64_t last_submitted_cam_seq_ = 0;
    std::size_t ticks_since_motion_notify_ = 0;
    std::size_t motion_notify_divisor_ = 20;

    std::mutex work_mutex_;
    std::condition_variable_any work_cv_;
    realsense_camera::DepthFrameConstPtr pending_frame_;
    kernel::PoseSnapshot latest_pose_for_worker_;
    bool latest_camera_healthy_ = false;
    bool work_pending_ = false;
    bool reset_worker_requested_ = false;

    std::mutex output_mutex_;
    std::vector<double> published_local_patch_;
    std::vector<double> published_wheel_profiles_;
    bool published_valid_ = false;
    double published_coverage_ = 0.0;
    std::size_t published_sequence_ = 0;
    std::size_t last_copied_sequence_ = 0;

    std::jthread worker_thread_;
};

} // namespace rmcs_elevation_mapping

#include <pluginlib/class_list_macros.hpp>

PLUGINLIB_EXPORT_CLASS(rmcs_elevation_mapping::ElevationMapperComponent, rmcs_executor::Component)
