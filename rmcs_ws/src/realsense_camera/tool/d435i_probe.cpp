#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>
#include <string>
#include <vector>

#include "realsense_camera/d435i_driver.hpp"

int main() {
    realsense_camera::D435iDriver driver;
    realsense_camera::D435iDriver::Config cfg;
    std::string err;
    if (!driver.open(cfg, err)) {
        std::cerr << "Failed to open RealSense D435i: " << err << "\n";
        return 1;
    }

    std::cout << "Opened " << driver.resolved_video_device() << " (" << driver.actual_width() << "x"
              << driver.actual_height() << "@" << cfg.fps
              << "fps, iio_imu=" << (driver.has_iio_imu() ? "enabled" : "unavailable") << ")\n";

    realsense_camera::DepthFrame frame;
    const auto t0 = std::chrono::steady_clock::now();
    int captured = 0;
    for (int i = 0; i < 15; ++i) {
        if (driver.grab_depth_frame(frame, 150))
            ++captured;
    }
    const double elapsed =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();

    std::vector<std::uint16_t> valid;
    valid.reserve(frame.data.size());
    for (const auto d : frame.data) {
        if (d > 0)
            valid.push_back(d);
    }
    std::sort(valid.begin(), valid.end());

    const double fps = elapsed > 1e-6 ? static_cast<double>(captured) / elapsed : 0.0;
    std::cout << "Captured " << captured << "/15 frames (" << fps
              << " fps), valid pixels=" << valid.size() << "/" << frame.data.size();
    if (!valid.empty()) {
        std::cout << " min=" << valid.front() << "mm med=" << valid[valid.size() / 2]
                  << "mm max=" << valid.back() << "mm";
    }
    std::cout << "\n";

    if (driver.has_iio_imu()) {
        const auto imu = driver.read_iio_imu();
        if (imu.valid) {
            const double pitch_deg = std::atan2(-imu.accel_mps2.x(), imu.accel_mps2.z()) * 180.0
                                   / 3.14159265358979323846;
            const double roll_deg =
                std::atan2(imu.accel_mps2.y(), imu.accel_mps2.z()) * 180.0 / 3.14159265358979323846;
            std::cout << "IMU accel_cam=(" << imu.accel_mps2.x() << ", " << imu.accel_mps2.y()
                      << ", " << imu.accel_mps2.z() << ") m/s^2 -> tilt pitch_down=" << pitch_deg
                      << " deg, roll=" << roll_deg << " deg\n";
        }
    }
    return captured > 0 ? 0 : 1;
}
