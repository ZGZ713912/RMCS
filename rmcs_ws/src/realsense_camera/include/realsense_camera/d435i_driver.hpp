#pragma once

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <string>
#include <vector>

#include <eigen3/Eigen/Core>
#include <fcntl.h>
#include <linux/videodev2.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>

#include "realsense_camera/depth_frame.hpp"

namespace realsense_camera {

// Standalone Linux V4L2 Z16 depth capture + HID-IIO IMU driver for Intel RealSense D435i.
// Patterned after hikcamera: clean RAII lifecycle, zero external SDK dependencies.
class D435iDriver final {
public:
    struct Config {
        std::string video_device; // Empty = auto-discover Intel RealSense Z16 /dev/video* device.
        int width = 640;
        int height = 480;
        int fps = 30;
        double fx = 382.0;
        double fy = 382.0;
        double cx = 320.0;
        double cy = 240.0;
        double depth_scale_m = 0.001;
        double transport_delay_ms = 25.0;
        bool enable_iio_imu = true;
        // Axis transform from Linux HID-IIO (BMI055 raw) -> optical (X=right, Y=down, Z=fwd)
        // matches librealsense dm_v2_imu_calib_parser (_imu_2_depth_rot = diag(-1, 1, -1)),
        // then optical -> robotics camera_link (X=fwd, Y=left, Z=up):
        //   cam = (-hid.z, +hid.x, -hid.y), det = +1.
        Eigen::Vector3d imu_axis_signs{1.0, 1.0, 1.0};
    };

    D435iDriver() = default;
    ~D435iDriver() { close(); }

    D435iDriver(const D435iDriver&) = delete;
    D435iDriver& operator=(const D435iDriver&) = delete;

    bool open(const Config& config, std::string& error_out) {
        close();
        config_ = config;
        const std::string dev =
            config_.video_device.empty() ? discover_z16_device() : config_.video_device;
        if (dev.empty()) {
            error_out = "No Intel RealSense Z16 V4L2 depth device found under /dev/video*";
            return false;
        }
        resolved_video_device_ = dev;

        fd_ = ::open(dev.c_str(), O_RDWR | O_NONBLOCK);
        if (fd_ < 0) {
            error_out = "Failed to open " + dev + ": " + std::strerror(errno);
            return false;
        }

        v4l2_format fmt{};
        fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        fmt.fmt.pix.width = static_cast<std::uint32_t>(config_.width);
        fmt.fmt.pix.height = static_cast<std::uint32_t>(config_.height);
        fmt.fmt.pix.pixelformat = v4l2_fourcc('Z', '1', '6', ' ');
        fmt.fmt.pix.field = V4L2_FIELD_NONE;
        if (xioctl(fd_, VIDIOC_S_FMT, &fmt) < 0) {
            error_out = "VIDIOC_S_FMT (Z16) failed on " + dev + ": " + std::strerror(errno);
            close();
            return false;
        }
        actual_width_ = static_cast<int>(fmt.fmt.pix.width);
        actual_height_ = static_cast<int>(fmt.fmt.pix.height);

        v4l2_streamparm parm{};
        parm.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        parm.parm.capture.timeperframe.numerator = 1;
        parm.parm.capture.timeperframe.denominator =
            static_cast<std::uint32_t>(std::max(1, config_.fps));
        xioctl(fd_, VIDIOC_S_PARM, &parm);

        v4l2_requestbuffers req{};
        req.count = 4;
        req.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        req.memory = V4L2_MEMORY_MMAP;
        if (xioctl(fd_, VIDIOC_REQBUFS, &req) < 0 || req.count < 2) {
            error_out = "VIDIOC_REQBUFS failed on " + dev + ": " + std::strerror(errno);
            close();
            return false;
        }

        buffers_.resize(req.count);
        for (std::uint32_t i = 0; i < req.count; ++i) {
            v4l2_buffer buf{};
            buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
            buf.memory = V4L2_MEMORY_MMAP;
            buf.index = i;
            if (xioctl(fd_, VIDIOC_QUERYBUF, &buf) < 0) {
                error_out = "VIDIOC_QUERYBUF failed: " + std::string(std::strerror(errno));
                close();
                return false;
            }
            void* ptr =
                ::mmap(nullptr, buf.length, PROT_READ | PROT_WRITE, MAP_SHARED, fd_, buf.m.offset);
            if (ptr == MAP_FAILED) {
                error_out = "mmap failed: " + std::string(std::strerror(errno));
                close();
                return false;
            }
            buffers_[i] = MappedBuffer{ptr, buf.length};
            if (xioctl(fd_, VIDIOC_QBUF, &buf) < 0) {
                error_out = "VIDIOC_QBUF failed: " + std::string(std::strerror(errno));
                close();
                return false;
            }
        }

        v4l2_buf_type type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        if (xioctl(fd_, VIDIOC_STREAMON, &type) < 0) {
            error_out = "VIDIOC_STREAMON failed: " + std::string(std::strerror(errno));
            close();
            return false;
        }
        streaming_ = true;

        if (config_.enable_iio_imu)
            discover_iio_imu();

        return true;
    }

    void close() {
        if (fd_ >= 0 && streaming_) {
            v4l2_buf_type type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
            xioctl(fd_, VIDIOC_STREAMOFF, &type);
        }
        streaming_ = false;
        for (auto& buf : buffers_) {
            if (buf.ptr != nullptr && buf.ptr != MAP_FAILED)
                ::munmap(buf.ptr, buf.length);
        }
        buffers_.clear();
        if (fd_ >= 0) {
            ::close(fd_);
            fd_ = -1;
        }
        accel_iio_dir_.clear();
        gyro_iio_dir_.clear();
    }

    [[nodiscard]] bool is_open() const noexcept { return fd_ >= 0 && streaming_; }
    [[nodiscard]] bool has_iio_imu() const noexcept {
        return !accel_iio_dir_.empty() && !gyro_iio_dir_.empty();
    }
    [[nodiscard]] const std::string& resolved_video_device() const noexcept {
        return resolved_video_device_;
    }
    [[nodiscard]] int actual_width() const noexcept { return actual_width_; }
    [[nodiscard]] int actual_height() const noexcept { return actual_height_; }

    bool grab_depth_frame(DepthFrame& out_frame, int timeout_ms = 100) {
        if (!is_open())
            return false;

        pollfd pfd{};
        pfd.fd = fd_;
        pfd.events = POLLIN;
        const int pr = ::poll(&pfd, 1, timeout_ms);
        if (pr <= 0 || !(pfd.revents & POLLIN))
            return false;

        v4l2_buffer buf{};
        buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        buf.memory = V4L2_MEMORY_MMAP;
        if (xioctl(fd_, VIDIOC_DQBUF, &buf) < 0)
            return false;

        const auto capture_now = DepthFrame::Clock::now();
        const std::size_t expected_pixels =
            static_cast<std::size_t>(actual_width_) * static_cast<std::size_t>(actual_height_);
        const std::size_t expected_bytes = expected_pixels * sizeof(std::uint16_t);

        bool copied = false;
        if (buf.index < buffers_.size() && buf.bytesused >= expected_bytes) {
            out_frame.intrinsics.width = actual_width_;
            out_frame.intrinsics.height = actual_height_;
            out_frame.intrinsics.fx = config_.fx;
            out_frame.intrinsics.fy = config_.fy;
            out_frame.intrinsics.cx = config_.cx;
            out_frame.intrinsics.cy = config_.cy;
            out_frame.intrinsics.depth_scale_m = config_.depth_scale_m;
            out_frame.sequence = ++frame_sequence_;
            out_frame.capture_time = capture_now;
            out_frame.exposure_time =
                capture_now
                - std::chrono::duration_cast<DepthFrame::Clock::duration>(
                    std::chrono::duration<double, std::milli>(config_.transport_delay_ms));
            out_frame.data.resize(expected_pixels);
            std::memcpy(out_frame.data.data(), buffers_[buf.index].ptr, expected_bytes);
            copied = true;
        }

        xioctl(fd_, VIDIOC_QBUF, &buf);
        return copied;
    }

    bool open_imu_only(const Config& config) {
        config_ = config;
        accel_iio_dir_.clear();
        gyro_iio_dir_.clear();
        if (config_.enable_iio_imu)
            discover_iio_imu();
        return has_iio_imu();
    }

    ImuSample read_iio_imu() const {
        ImuSample sample;
        if (!has_iio_imu())
            return sample;

        double ax = 0.0, ay = 0.0, az = 0.0;
        double gx = 0.0, gy = 0.0, gz = 0.0;
        if (!read_iio_double(accel_iio_dir_ + "/in_accel_x_raw", ax)
            || !read_iio_double(accel_iio_dir_ + "/in_accel_y_raw", ay)
            || !read_iio_double(accel_iio_dir_ + "/in_accel_z_raw", az)
            || !read_iio_double(gyro_iio_dir_ + "/in_anglvel_x_raw", gx)
            || !read_iio_double(gyro_iio_dir_ + "/in_anglvel_y_raw", gy)
            || !read_iio_double(gyro_iio_dir_ + "/in_anglvel_z_raw", gz)) {
            return sample;
        }

        const Eigen::Vector3d a_hid(ax * accel_scale_, ay * accel_scale_, az * accel_scale_);
        const Eigen::Vector3d g_hid(gx * gyro_scale_, gy * gyro_scale_, gz * gyro_scale_);

        // Official librealsense D435i/D455/D457 HID-IIO -> optical frame alignment:
        //   v_opt (X=right, Y=down, Z=forward) = (-v_hid.x, +v_hid.y, -v_hid.z)
        // Optical -> robotics camera_link (X=forward, Y=left, Z=up):
        //   v_cam = (+v_opt.z, -v_opt.x, -v_opt.y) = (-v_hid.z, +v_hid.x, -v_hid.y), det = +1.
        const Eigen::Vector3d a_cam(-a_hid.z(), a_hid.x(), -a_hid.y());
        const Eigen::Vector3d g_cam(-g_hid.z(), g_hid.x(), -g_hid.y());
        sample.accel_mps2 = a_cam.cwiseProduct(config_.imu_axis_signs);
        sample.gyro_rad_s = g_cam.cwiseProduct(config_.imu_axis_signs);
        sample.timestamp = ImuSample::Clock::now();
        sample.valid = sample.accel_mps2.allFinite() && sample.gyro_rad_s.allFinite();
        return sample;
    }

    static std::string discover_z16_device() {
        namespace fs = std::filesystem;
        std::vector<std::string> candidates;
        std::error_code ec;
        for (const auto& entry : fs::directory_iterator("/dev", ec)) {
            const auto name = entry.path().filename().string();
            if (name.starts_with("video"))
                candidates.push_back(entry.path().string());
        }
        std::sort(candidates.begin(), candidates.end());

        for (const auto& path : candidates) {
            const int fd = ::open(path.c_str(), O_RDWR | O_NONBLOCK);
            if (fd < 0)
                continue;

            v4l2_capability cap{};
            bool is_realsense = false;
            if (xioctl(fd, VIDIOC_QUERYCAP, &cap) == 0) {
                const std::string card(reinterpret_cast<const char*>(cap.card));
                if (card.find("RealSense") != std::string::npos
                    || card.find("Intel") != std::string::npos) {
                    is_realsense = true;
                }
            }

            bool has_z16 = false;
            if (is_realsense) {
                v4l2_fmtdesc desc{};
                desc.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
                for (desc.index = 0; xioctl(fd, VIDIOC_ENUM_FMT, &desc) == 0; ++desc.index) {
                    if (desc.pixelformat == v4l2_fourcc('Z', '1', '6', ' ')) {
                        has_z16 = true;
                        break;
                    }
                }
            }
            ::close(fd);
            if (has_z16)
                return path;
        }
        return {};
    }

private:
    struct MappedBuffer {
        void* ptr = nullptr;
        std::size_t length = 0;
    };

    static int xioctl(int fd, unsigned long request, void* arg) {
        int r = 0;
        do {
            r = ::ioctl(fd, request, arg);
        } while (r == -1 && errno == EINTR);
        return r;
    }

    static bool read_iio_double(const std::string& path, double& value_out) {
        std::ifstream file(path);
        if (!file.is_open())
            return false;
        file >> value_out;
        return !file.fail() && std::isfinite(value_out);
    }

    void discover_iio_imu() {
        namespace fs = std::filesystem;
        std::error_code ec;
        const fs::path base("/sys/bus/iio/devices");
        if (!fs::exists(base, ec))
            return;
        for (const auto& entry : fs::directory_iterator(base, ec)) {
            const auto dir = entry.path().string();
            std::ifstream name_file(dir + "/name");
            std::string name;
            if (!std::getline(name_file, name))
                continue;
            if (name == "accel_3d" && accel_iio_dir_.empty()) {
                double scale = 0.00980665;
                read_iio_double(dir + "/in_accel_scale", scale);
                accel_iio_dir_ = dir;
                accel_scale_ = scale;
            } else if (name == "gyro_3d" && gyro_iio_dir_.empty()) {
                double scale = 0.000001745;
                read_iio_double(dir + "/in_anglvel_scale", scale);
                gyro_iio_dir_ = dir;
                gyro_scale_ = scale;
            }
        }
    }

    Config config_{};
    std::string resolved_video_device_;
    int fd_ = -1;
    bool streaming_ = false;
    int actual_width_ = 640;
    int actual_height_ = 480;
    std::uint64_t frame_sequence_ = 0;
    std::vector<MappedBuffer> buffers_;

    std::string accel_iio_dir_;
    std::string gyro_iio_dir_;
    double accel_scale_ = 0.00980665;
    double gyro_scale_ = 0.000001745;
};

} // namespace realsense_camera
