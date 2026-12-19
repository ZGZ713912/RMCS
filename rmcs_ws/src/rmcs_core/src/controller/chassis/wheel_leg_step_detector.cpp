#include <array>
#include <chrono>
#include <mutex>
#include <optional>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <rmcs_executor/component.hpp>
#include <rmcs_msgs/imu_snapshot.hpp>
#include <rmcs_utility/rclcpp/node_mixin.hpp>
#include <sensor_msgs/msg/image.hpp>

#include "wheel_leg/joint_coordinates.hpp"
#include "wheel_leg/step_geometry.hpp"
#include "wheel_leg/step_jump.hpp"

namespace rmcs_core::controller::chassis {

class WheelLegStepDetector
    : public rmcs_executor::Component
    , public rclcpp::Node
    , public rmcs_utility::NodeMixin {
public:
    WheelLegStepDetector()
        : Node{get_component_name(), node::options()} {
        register_input("/chassis/control_enable", enabled_);
        register_input("/chassis/control_height", height_);
        register_input("/predefined/timestamp", timestamp_);
        register_input("/gimbal/yaw/angle", yaw_);
        register_input("/gimbal/pitch/angle", pitch_);
        register_input("/gimbal/imu/state", imu_);
        register_input("/wheel_leg/state/gravity", gravity_);
        register_input("/wheel_leg/state/velocity", velocity_);
        register_output("/chassis/step_jump/track", track_, wheel_leg::StepTrack{});
        register_output("/chassis/step_jump/distance", distance_, -1.);
        std::string topic;
        node::param("depth_topic", topic);
        subscription_ = create_subscription<Image>(
            topic, rclcpp::SensorDataQoS().keep_last(1),
            [this](Image::ConstSharedPtr image) { capture(*image); });
    }

    void update() override {
        *track_ = {};
        *distance_ = -1.;
        const double t = std::chrono::duration<double>(timestamp_->time_since_epoch()).count();
        const double dt = t - last_tick_;
        last_tick_ = t;
        if (imu_->timestamp != last_imu_) {
            last_imu_ = imu_->timestamp;
            imu_time_ = t;
        }
        const double vx = .03 * ((*velocity_)[4] - (*velocity_)[5]);
        if (!*enabled_
            || !(
                dt > 0. && dt < .02 && t - imu_time_ < .03 && std::abs(vx) < 4.
                && gravity_->allFinite() && std::abs(gravity_->norm() - 1.) < .01
                && std::abs(imu_->orientation.norm() - 1.) < .01 && std::isfinite(*yaw_)
                && std::isfinite(*pitch_) && std::abs(*height_ - .305) < .02)) {
            ++generation_;
            speed_ = travel_ = 0.;
            return;
        }
        speed_ += dt / (.03 + dt) * (vx - speed_);
        travel_ += vx * dt;
        // The control thread never waits for depth processing or an image copy.
        if (std::unique_lock lock(mutex_, std::try_to_lock); lock) {
            history_[cursor_++ % history_.size()] = {
                generation_, t, travel_, *yaw_, *pitch_, *height_, *gravity_, imu_->orientation};
            cached_ = result_;
        }
        if (cached_.generation == generation_ && cached_.count >= 3 && t >= cached_.stamp
            && t - cached_.stamp <= .10) {
            *distance_ = cached_.edge - travel_;
            *track_ = wheel_leg::StepTrack{cached_.id, *distance_, cached_.heading, speed_};
        }
    }

private:
    using Image = sensor_msgs::msg::Image;
    struct Pose {
        std::size_t generation;
        double stamp, travel, yaw, pitch, height;
        Eigen::Vector3d gravity;
        Eigen::Quaterniond imu;
    };
    static std::optional<wheel_leg::StepFront> detect(const Image& image, const Pose& p) {
        if (image.width != 640 || image.height != 480 || image.step < 1280 || image.is_bigendian
            || image.data.size() != std::size_t(image.step) * 480
            || (image.encoding != "16UC1" && image.encoding != "mono16"))
            return {};
        using V = Eigen::Vector3d;
        const V up = -p.gravity.normalized();
        const V left = up.cross(V::UnitX()).normalized();
        Eigen::Matrix3d level;
        level.row(0) = left.cross(up);
        level.row(1) = left;
        level.row(2) = up;
        const Eigen::AngleAxisd yaw(p.yaw, V::UnitZ());
        const Eigen::Matrix3d relative =
            (yaw * Eigen::AngleAxisd(p.pitch, V::UnitY())).toRotationMatrix();
        const V pivot{0., .000871, .081497}, joint{.000289, .000442, .096999};
        const V lens =
            level
                * (pivot + yaw * joint + relative * (V{.109489, .044013, .209216} - pivot - joint))
            + V{0., 0., p.height};
        const Eigen::Matrix3d predicted = level * relative;
        const V measured_up = predicted * (p.imu.conjugate() * V::UnitZ());
        if (!(measured_up.z() > .995))
            return {};
        const auto correction = Eigen::Quaterniond::FromTwoVectors(measured_up, V::UnitZ());
        return wheel_leg::step_front(
            image.data.data(), image.step, correction.toRotationMatrix() * predicted, lens);
    }

    void capture(const Image& image) {
        const auto stamp =
            std::int64_t(image.header.stamp.sec) * 1000000000LL + image.header.stamp.nanosec;
        const double age = (now().nanoseconds() - stamp) * 1e-9;
        const double t =
            std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch())
                .count()
            - age;
        Pose pose{};
        {
            std::lock_guard lock(mutex_);
            if (!(age >= 0. && age < .10 && stamp > last_stamp_ && t > result_.stamp)) {
                result_.count = 0;
                return;
            }
            last_stamp_ = stamp;
            for (const auto& p : history_)
                if (p.stamp <= t && p.stamp > pose.stamp)
                    pose = p;
        }
        const auto front = t - pose.stamp < .005 ? detect(image, pose) : std::nullopt;
        std::lock_guard lock(mutex_);
        result_.observe(front, pose.generation, pose.travel, t);
    }

    InputInterface<bool> enabled_;
    InputInterface<double> yaw_, pitch_, height_;
    InputInterface<std::chrono::steady_clock::time_point> timestamp_;
    InputInterface<rmcs_msgs::ImuSnapshot> imu_;
    InputInterface<Eigen::Vector3d> gravity_;
    InputInterface<wheel_leg::JointVector> velocity_;
    OutputInterface<wheel_leg::StepTrack> track_;
    OutputInterface<double> distance_;
    rmcs_msgs::BoardClock::time_point last_imu_{};
    double last_tick_ = 0., imu_time_ = 0., travel_ = 0., speed_ = 0.;
    std::size_t cursor_ = 0, generation_ = 1;
    std::mutex mutex_;
    std::array<Pose, 160> history_{};
    std::int64_t last_stamp_ = 0;
    wheel_leg::StepEstimate result_{}, cached_{};
    rclcpp::Subscription<Image>::SharedPtr subscription_;
};

} // namespace rmcs_core::controller::chassis

#include <pluginlib/class_list_macros.hpp>

PLUGINLIB_EXPORT_CLASS(
    rmcs_core::controller::chassis::WheelLegStepDetector, rmcs_executor::Component)
