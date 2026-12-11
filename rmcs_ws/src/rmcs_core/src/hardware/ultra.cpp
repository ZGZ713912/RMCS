#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>

#include <librmcs/board/rmcs_board_ultra.hpp>
#include <librmcs/data/datas.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp/node.hpp>
#include <rclcpp/node_options.hpp>
#include <rmcs_executor/component.hpp>

namespace rmcs_core::hardware {

class UltraEcatTest
    : public rmcs_executor::Component
    , public rclcpp::Node
    , public librmcs::board::RmcsBoardUltra::Callback {
    using Clock = std::chrono::steady_clock;
    using Payload = std::array<std::byte, 8>;

public:
    UltraEcatTest()
        : Node{
              get_component_name(),
              rclcpp::NodeOptions{}.automatically_declare_parameters_from_overrides(true)}
        , can_id_(read_parameter("can_id", 0x7ff))
        , tx_port_(read_parameter("can_tx_port", Spec::kCans.size() - 1))
        , rx_port_(read_parameter("can_rx_port", Spec::kCans.size() - 1))
        , ethercat_interface_(get_parameter("ethercat_interface").as_string()) {
        if (tx_port_ == rx_port_ || ethercat_interface_.empty())
            throw std::invalid_argument{"Specify two distinct CAN ports and an EtherCAT interface"};

        board_.emplace(librmcs::board::EthercatOptions{.interface = ethercat_interface_}, *this);
        RCLCPP_INFO(
            get_logger(), "Ultra EtherCAT on %s, CAN%u -> CAN%u, ID 0x%03x",
            ethercat_interface_.c_str(), tx_port_, rx_port_, can_id_);
    }

    void update() override {
        using namespace std::chrono_literals;
        const auto now = Clock::now();
        if (now < next_probe_)
            return;
        next_probe_ = now + 1s;

        if (report_previous_probe()) {
            const auto sequence = sequence_++;
            const Payload payload{
                std::byte{0x55},
                std::byte{0xaa},
                std::byte{0x12},
                std::byte{0x34},
                static_cast<std::byte>(sequence & 0xff),
                static_cast<std::byte>((sequence >> 8) & 0xff),
                static_cast<std::byte>((sequence >> 16) & 0xff),
                static_cast<std::byte>(sequence >> 24)};
            {
                const std::lock_guard lock{mutex_};
                pending_payload_ = payload;
            }
            if (!board_->try_can_transmit(
                    Spec::kCans[tx_port_],
                    {.can_id = can_id_, .can_data = std::span<const std::byte>{payload}})) {
                {
                    const std::lock_guard lock{mutex_};
                    pending_payload_.reset();
                }
                RCLCPP_WARN(get_logger(), "Ultra CAN loopback transmit was not accepted");
            }
        }
    }

private:
    void can_receive_callback(const Spec::Can& can, const View::Can& data) override {
        if (can != Spec::kCans[rx_port_] || data.can_id != can_id_)
            return;

        const std::lock_guard lock{mutex_};
        if (pending_payload_) {
            if (!data.is_fdcan && !data.is_extended_can_id && !data.is_remote_transmission
                && std::ranges::equal(data.can_data, *pending_payload_))
                probe_passed_ = true;
            else
                probe_mismatch_ = true;
        }
    }

    void accelerometer_receive_callback(const View::ImuAccelerometer& data) override {
        const std::lock_guard lock{mutex_};
        accelerometer_ = data;
    }

    void gyroscope_receive_callback(const View::ImuGyroscope& data) override {
        const std::lock_guard lock{mutex_};
        gyroscope_ = data;
    }

    bool report_previous_probe() {
        bool sent, passed, mismatch;
        std::optional<View::ImuAccelerometer> accelerometer;
        std::optional<View::ImuGyroscope> gyroscope;
        {
            const std::lock_guard lock{mutex_};
            sent = pending_payload_.has_value();
            passed = probe_passed_;
            mismatch = probe_mismatch_;
            pending_payload_.reset();
            probe_passed_ = probe_mismatch_ = false;
            accelerometer.swap(accelerometer_);
            gyroscope.swap(gyroscope_);
        }

        if (!board_->connected()) {
            RCLCPP_WARN(
                get_logger(), "Ultra EtherCAT session disconnected. Restart the test to reconnect");
            return false;
        }

        if (sent && passed)
            RCLCPP_INFO(get_logger(), "Ultra CAN loopback passed, sequence=%u", sequence_ - 1);
        if (sent && mismatch)
            RCLCPP_WARN(
                get_logger(), "Ultra CAN loopback received a mismatched frame, sequence=%u",
                sequence_ - 1);
        if (sent && !passed && !mismatch)
            RCLCPP_WARN(get_logger(), "Ultra CAN loopback timed out, sequence=%u", sequence_ - 1);

        log_imu_sample("accel", accelerometer);
        log_imu_sample("gyro", gyroscope);
        return true;
    }

    template <typename Sample>
    void log_imu_sample(const char* name, const std::optional<Sample>& sample) {
        if (sample) {
            RCLCPP_INFO(
                get_logger(), "BMI088 %s raw=[%d, %d, %d], timestamp=%u (0.25 us ticks)", name,
                sample->x, sample->y, sample->z, sample->timestamp_quarter_us);
        } else {
            RCLCPP_WARN(get_logger(), "No new BMI088 %s sample", name);
        }
    }

    uint32_t read_parameter(const std::string& name, uint32_t maximum) {
        const auto value = get_parameter(name).as_int();
        if (value < 0 || value > maximum)
            throw std::invalid_argument{name + " is out of range"};
        return static_cast<uint32_t>(value);
    }

    const uint32_t can_id_, tx_port_, rx_port_;
    const std::string ethercat_interface_;
    Clock::time_point next_probe_{};
    uint32_t sequence_ = 0;

    std::mutex mutex_;
    std::optional<Payload> pending_payload_;
    bool probe_passed_ = false;
    bool probe_mismatch_ = false;
    std::optional<View::ImuAccelerometer> accelerometer_;
    std::optional<View::ImuGyroscope> gyroscope_;
    std::optional<librmcs::board::RmcsBoardUltra> board_;
};

} // namespace rmcs_core::hardware

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(rmcs_core::hardware::UltraEcatTest, rmcs_executor::Component)
