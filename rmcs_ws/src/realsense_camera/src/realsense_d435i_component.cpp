#include <atomic>
#include <chrono>
#include <cstdint>
#include <memory>
#include <mutex>
#include <stop_token>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <eigen3/Eigen/Geometry>
#include <rclcpp/logging.hpp>
#include <rclcpp/node.hpp>
#include <rmcs_executor/component.hpp>

#include "realsense_camera/d435i_driver.hpp"
#include "realsense_camera/depth_frame.hpp"
#include "realsense_camera/imu_ekf.hpp"

namespace realsense_camera {

class RealsenseD435iComponent
    : public rmcs_executor::Component
    , public rclcpp::Node {
public:
    explicit RealsenseD435iComponent()
        : Node(
              get_component_name(),
              rclcpp::NodeOptions{}.automatically_declare_parameters_from_overrides(true)) {
        config_.video_device = get_parameter_or<std::string>("video_device", "");
        config_.width = static_cast<int>(get_parameter_or<std::int64_t>("width", 640));
        config_.height = static_cast<int>(get_parameter_or<std::int64_t>("height", 480));
        config_.fps = static_cast<int>(get_parameter_or<std::int64_t>("fps", 30));
        config_.fx = get_parameter_or<double>("fx", 382.0);
        config_.fy = get_parameter_or<double>("fy", 382.0);
        config_.cx = get_parameter_or<double>("cx", 320.0);
        config_.cy = get_parameter_or<double>("cy", 240.0);
        config_.depth_scale_m = get_parameter_or<double>("depth_scale_m", 0.001);
        config_.transport_delay_ms = get_parameter_or<double>("transport_delay_ms", 25.0);
        config_.enable_iio_imu = get_parameter_or<bool>("enable_iio_imu", true);
        const auto signs = get_parameter_or<std::vector<double>>("imu_axis_signs", {1.0, 1.0, 1.0});
        if (signs.size() == 3)
            config_.imu_axis_signs = Eigen::Vector3d{signs[0], signs[1], signs[2]};
        imu_poll_hz_ = get_parameter_or<double>("imu_poll_hz", 200.0);
        stale_timeout_ms_ = get_parameter_or<double>("stale_timeout_ms", 250.0);

        register_input("/chassis/reset_count", reset_count_, false);

        register_output("/perception/depth_camera/frame", depth_frame_, DepthFrameConstPtr{});
        register_output(
            "/perception/depth_camera/frame_sequence", frame_sequence_, std::uint64_t{0});
        register_output("/perception/depth_camera/healthy", healthy_, false);
        register_output("/perception/depth_camera/imu/healthy", imu_healthy_, false);
        register_output(
            "/perception/depth_camera/imu/quaternion", imu_quaternion_,
            Eigen::Quaterniond::Identity());
        register_output(
            "/perception/depth_camera/imu/angular_velocity", imu_angular_velocity_,
            Eigen::Vector3d::Zero());
        register_output(
            "/perception/depth_camera/imu/acceleration", imu_acceleration_,
            Eigen::Vector3d::Zero());

        capture_thread_ =
            std::jthread{[this](const std::stop_token& stop_token) { capture_loop(stop_token); }};
        if (config_.enable_iio_imu) {
            imu_thread_ =
                std::jthread{[this](const std::stop_token& stop_token) { imu_loop(stop_token); }};
        }
    }

    ~RealsenseD435iComponent() override {
        if (capture_thread_.joinable()) {
            capture_thread_.request_stop();
            capture_thread_.join();
        }
        if (imu_thread_.joinable()) {
            imu_thread_.request_stop();
            imu_thread_.join();
        }
    }

    void update() override {
        if (reset_count_.ready() && *reset_count_ != last_reset_count_) {
            last_reset_count_ = *reset_count_;
            reset_imu_requested_.store(true, std::memory_order_release);
        }

        const auto now = std::chrono::steady_clock::now();

        {
            const std::unique_lock lock{depth_mutex_, std::try_to_lock};
            if (lock.owns_lock()) {
                if (latest_frame_) {
                    *depth_frame_ = latest_frame_;
                    *frame_sequence_ = latest_frame_->sequence;
                }
                const double age_ms =
                    latest_frame_
                        ? std::chrono::duration<double, std::milli>(
                              now - latest_frame_->capture_time)
                              .count()
                        : 1e9;
                *healthy_ =
                    device_open_.load(std::memory_order_relaxed) && age_ms <= stale_timeout_ms_;
            }
        }

        {
            const std::unique_lock lock{imu_mutex_, std::try_to_lock};
            if (lock.owns_lock()) {
                const double imu_age_ms =
                    imu_initialized_
                        ? std::chrono::duration<double, std::milli>(now - latest_imu_time_).count()
                        : 1e9;
                *imu_healthy_ = imu_initialized_ && imu_age_ms <= 200.0;
                if (imu_initialized_) {
                    *imu_quaternion_ = latest_imu_quaternion_;
                    *imu_angular_velocity_ = latest_imu_gyro_;
                    *imu_acceleration_ = latest_imu_accel_;
                }
            }
        }
    }

private:
    void capture_loop(const std::stop_token& stop_token) {
        D435iDriver driver;
        D435iDriver::Config depth_cfg = config_;
        depth_cfg.enable_iio_imu = false; // Handled on dedicated high-rate imu_thread_.

        while (!stop_token.stop_requested()) {
            if (!driver.is_open()) {
                device_open_.store(false, std::memory_order_relaxed);
                std::string error;
                if (!driver.open(depth_cfg, error)) {
                    RCLCPP_WARN_THROTTLE(
                        get_logger(), *get_clock(), 3000, "RealSense D435i open pending: %s",
                        error.c_str());
                    std::this_thread::sleep_for(std::chrono::milliseconds(500));
                    continue;
                }
                device_open_.store(true, std::memory_order_relaxed);
                RCLCPP_INFO(
                    get_logger(), "RealSense D435i depth opened on %s (%dx%d@%dfps)",
                    driver.resolved_video_device().c_str(), driver.actual_width(),
                    driver.actual_height(), config_.fps);
            }

            auto frame = std::make_shared<DepthFrame>();
            if (driver.grab_depth_frame(*frame, 40)) {
                const std::scoped_lock lock{depth_mutex_};
                latest_frame_ = std::move(frame);
            }
        }
        driver.close();
        device_open_.store(false, std::memory_order_relaxed);
    }

    // Dedicated high-rate (default 200 Hz) IIO IMU polling & attitude integration thread
    // decoupled from V4L2 depth frame blocking poll().
    void imu_loop(const std::stop_token& stop_token) {
        D435iDriver imu_reader;
        AttitudeFilter attitude_filter;
        const auto period = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
            std::chrono::duration<double>(1.0 / std::clamp(imu_poll_hz_, 20.0, 400.0)));
        auto last_imu_time = std::chrono::steady_clock::time_point{};
        bool logged_open = false;

        while (!stop_token.stop_requested()) {
            if (!imu_reader.has_iio_imu()) {
                if (!imu_reader.open_imu_only(config_)) {
                    RCLCPP_WARN_THROTTLE(
                        get_logger(), *get_clock(), 5000,
                        "RealSense D435i HID-IIO IMU unavailable under /sys/bus/iio/devices");
                    std::this_thread::sleep_for(std::chrono::milliseconds(500));
                    continue;
                }
                if (!logged_open) {
                    RCLCPP_INFO(
                        get_logger(), "RealSense D435i HID-IIO IMU active at %.0f Hz",
                        std::clamp(imu_poll_hz_, 20.0, 400.0));
                    logged_open = true;
                }
            }

            const auto loop_start = std::chrono::steady_clock::now();
            if (reset_imu_requested_.exchange(false, std::memory_order_acq_rel))
                attitude_filter.reset();

            const auto imu = imu_reader.read_iio_imu();
            if (imu.valid) {
                if (!attitude_filter.initialized()) {
                    if (attitude_filter.reset_from_accel(imu.accel_mps2))
                        last_imu_time = imu.timestamp;
                } else {
                    const double dt =
                        std::chrono::duration<double>(imu.timestamp - last_imu_time).count();
                    last_imu_time = imu.timestamp;
                    attitude_filter.update(imu.gyro_rad_s, imu.accel_mps2, dt);
                }

                if (attitude_filter.initialized()) {
                    const std::scoped_lock lock{imu_mutex_};
                    latest_imu_quaternion_ = attitude_filter.quaternion();
                    latest_imu_gyro_ = imu.gyro_rad_s - attitude_filter.gyro_bias();
                    latest_imu_accel_ = imu.accel_mps2;
                    latest_imu_time_ = imu.timestamp;
                    imu_initialized_ = true;
                }
            }

            std::this_thread::sleep_until(loop_start + period);
        }
    }

    InputInterface<std::size_t> reset_count_;

    OutputInterface<DepthFrameConstPtr> depth_frame_;
    OutputInterface<std::uint64_t> frame_sequence_;
    OutputInterface<bool> healthy_;
    OutputInterface<bool> imu_healthy_;
    OutputInterface<Eigen::Quaterniond> imu_quaternion_;
    OutputInterface<Eigen::Vector3d> imu_angular_velocity_;
    OutputInterface<Eigen::Vector3d> imu_acceleration_;

    D435iDriver::Config config_{};
    double imu_poll_hz_ = 200.0;
    double stale_timeout_ms_ = 250.0;

    std::size_t last_reset_count_ = 0;
    std::atomic<bool> device_open_{false};
    std::atomic<bool> reset_imu_requested_{false};

    std::mutex depth_mutex_;
    DepthFrameConstPtr latest_frame_;

    std::mutex imu_mutex_;
    Eigen::Quaterniond latest_imu_quaternion_ = Eigen::Quaterniond::Identity();
    Eigen::Vector3d latest_imu_gyro_ = Eigen::Vector3d::Zero();
    Eigen::Vector3d latest_imu_accel_ = Eigen::Vector3d::Zero();
    std::chrono::steady_clock::time_point latest_imu_time_{};
    bool imu_initialized_ = false;

    std::jthread capture_thread_;
    std::jthread imu_thread_;
};

} // namespace realsense_camera

#include <pluginlib/class_list_macros.hpp>

PLUGINLIB_EXPORT_CLASS(realsense_camera::RealsenseD435iComponent, rmcs_executor::Component)
