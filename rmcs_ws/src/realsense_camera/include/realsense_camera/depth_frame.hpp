#pragma once

#include <chrono>
#include <cstdint>
#include <memory>
#include <vector>

#include <eigen3/Eigen/Core>

namespace realsense_camera {

struct DepthIntrinsics {
    int width = 640;
    int height = 480;
    double fx = 382.0;
    double fy = 382.0;
    double cx = 320.0;
    double cy = 240.0;
    double depth_scale_m = 0.001; // 1 mm per Z16 unit on Intel RealSense D435i.
};

struct DepthFrame {
    using Clock = std::chrono::steady_clock;

    DepthIntrinsics intrinsics{};
    std::uint64_t sequence = 0;
    Clock::time_point capture_time{};
    Clock::time_point exposure_time{};
    std::vector<std::uint16_t> data;

    [[nodiscard]] bool valid() const noexcept {
        return intrinsics.width > 0 && intrinsics.height > 0
            && data.size()
                   == static_cast<std::size_t>(intrinsics.width)
                          * static_cast<std::size_t>(intrinsics.height);
    }
};

using DepthFrameConstPtr = std::shared_ptr<const DepthFrame>;

struct ImuSample {
    using Clock = std::chrono::steady_clock;

    // Camera link axes: X forward, Y left, Z up.
    Eigen::Vector3d accel_mps2 = Eigen::Vector3d::Zero();
    Eigen::Vector3d gyro_rad_s = Eigen::Vector3d::Zero();
    Clock::time_point timestamp{};
    bool valid = false;
};

} // namespace realsense_camera
