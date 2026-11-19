#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <mutex>
#include <numbers>
#include <stdexcept>
#include <string>
#include <thread>

#include <rclcpp/rclcpp.hpp>
#include <rmcs_executor/component.hpp>
#include <std_srvs/srv/trigger.hpp>

extern "C" {
#include <ethercat.h>
}

#include "hardware/evk/speed_loop.hpp"

namespace rmcs_core::hardware {

class EvkMotorTest
    : public rmcs_executor::Component
    , public rclcpp::Node {
public:
    EvkMotorTest()
        : Node(
              get_component_name(),
              rclcpp::NodeOptions{}.automatically_declare_parameters_from_overrides(true)) {
        interface_ = get_parameter("interface").as_string();
        target_ = get_parameter("target_velocity").as_double();
        kp_ = get_parameter("kp").as_double();
        ki_ = get_parameter("ki").as_double();
        limit_ = get_parameter("current_limit_a").as_double();
        if (!std::isfinite(target_) || !std::isfinite(limit_) || !std::isfinite(kp_)
            || !std::isfinite(ki_) || std::abs(target_) > 1 || limit_ <= 0 || limit_ > .3 || kp_ < 0
            || ki_ < 0)
            throw std::invalid_argument("Unsafe bench parameters");
        register_output("/evk/motor/velocity", velocity_output_, 0.0);
        register_output("/evk/connected", connected_output_, false);
        reset_service_ = create_service<std_srvs::srv::Trigger>(
            "~/reset", [this](
                           const std_srvs::srv::Trigger::Request::SharedPtr,
                           std_srvs::srv::Trigger::Response::SharedPtr response) {
                reset_requested_.store(true);
                response->success = true;
                response->message = "Stop queued: zero current, clear PI, no automatic restart";
            });
        worker_ = std::jthread([this](std::stop_token stop) { run(stop); });
    }

    ~EvkMotorTest() override {
        worker_.request_stop();
        if (worker_.joinable())
            worker_.join();
    }

    void update() override {
        last_executor_ns_.store(now_ns());
        *velocity_output_ = velocity_.load();
        *connected_output_ = connected_.load();
    }

private:
    static int64_t now_ns() {
        return std::chrono::duration_cast<std::chrono::nanoseconds>(
                   std::chrono::steady_clock::now().time_since_epoch())
            .count();
    }

    static uint32_t read32(const uint8_t* p) {
        return uint32_t(p[0]) | (uint32_t(p[1]) << 8) | (uint32_t(p[2]) << 16)
             | (uint32_t(p[3]) << 24);
    }

    static void write32(uint8_t* p, uint32_t value) {
        for (unsigned i = 0; i < 4; ++i)
            p[i] = static_cast<uint8_t>(value >> (i * 8));
    }

    void parse(const uint8_t* data, std::size_t length) {
        for (std::size_t cursor = 0; cursor < length;) {
            const auto flags = data[cursor];
            if ((flags & 15) == 0) {
                if (length - cursor < 6)
                    return;
                if (data[cursor + 1] == 0x11 && read32(data + cursor + 2) == nonce_)
                    session_ = true;
                cursor += 6;
                continue;
            }
            if ((flags & 15) != 2 || (flags & 0x20) || length - cursor < 3)
                return;
            const uint16_t header = data[cursor + 1] | (uint16_t(data[cursor + 2]) << 8);
            const std::size_t size = (flags & 0x80) ? ((header >> 13) & 7) + 1 : 0;
            cursor += 3;
            if (size > length - cursor)
                return;
            if ((header & 0x7ff) == 0x205 && size == 8 && !(flags & 0x40)) {
                const int16_t rpm =
                    static_cast<int16_t>((uint16_t(data[cursor + 2]) << 8) | data[cursor + 3]);
                velocity_.store(rpm * (2 * std::numbers::pi / 60));
                feedback_ns_ = now_ns();
            }
            cursor += size;
        }
    }

    void frame(const uint8_t* payload, std::size_t length) {
        std::fill(tx_.begin(), tx_.end(), 0);
        tx_[0] = 1;
        tx_[2] = length & 255;
        tx_[3] = length >> 8;
        write32(tx_.data() + 4, epoch_);
        write32(tx_.data() + 8, ++sequence_);
        std::memcpy(tx_.data() + 16, payload, length);
        pending_ = true;
    }

    void zero() {
        if (!session_ || !ec_slave[1].outputs)
            return;
        // Do not skip an unacknowledged stream sequence when requesting zero.
        const auto deadline = now_ns() + 20'000'000;
        while (pending_ && now_ns() < deadline) {
            write32(tx_.data() + 12, acknowledgement_);
            std::memcpy(ec_slave[1].outputs, tx_.data(), tx_.size());
            ec_send_processdata();
            if (ec_receive_processdata(2000) != expected_wkc_)
                return;
            const auto* input = ec_slave[1].inputs;
            if (read32(input + 4) == epoch_ && read32(input + 12) == sequence_)
                pending_ = false;
        }
        if (pending_)
            return;
        const std::array<uint8_t, 11> command{0x82, 0xfe, 0xe1, 0, 0, 0, 0, 0, 0, 0, 0};
        frame(command.data(), command.size());
        write32(tx_.data() + 12, acknowledgement_);
        std::memcpy(ec_slave[1].outputs, tx_.data(), tx_.size());
        for (unsigned attempt = 0; attempt < 10; ++attempt) {
            ec_send_processdata();
            if (ec_receive_processdata(2000) != expected_wkc_)
                return;
            const auto* input = ec_slave[1].inputs;
            if (read32(input + 4) == epoch_ && read32(input + 12) == sequence_) {
                pending_ = false;
                RCLCPP_INFO(get_logger(), "Zero-current request admitted by EVK");
                return;
            }
        }
    }

    void run(std::stop_token stop) {
        // SOEM 1.4's legacy API is process-global: this bench permits one instance.
        static std::mutex master_mutex;
        std::unique_lock ownership(master_mutex, std::try_to_lock);
        if (!ownership.owns_lock())
            return;
        while (!stop.stop_requested()) {
            connected_.store(false);
            bool opened = ec_init(interface_.c_str()) > 0;
            if (opened && ec_config_init(FALSE) == 1 && ec_slave[1].eep_id == 0x524d4353) {
                // Use the same non-overlapping mapping as the verified master.
                const int mapped = ec_config_map(iomap_.data());
                ec_send_processdata();
                ec_receive_processdata(2000);
                ec_slave[0].state = EC_STATE_OPERATIONAL;
                ec_writestate(0);
                if (mapped > 0 && mapped <= 2078 && ec_slave[1].Obytes == 1039
                    && ec_slave[1].Ibytes == 1039
                    && ec_statecheck(0, EC_STATE_OPERATIONAL, 100000) == EC_STATE_OPERATIONAL)
                    control(stop);
            }
            if (opened) {
                zero();
                ec_slave[0].state = EC_STATE_INIT;
                ec_writestate(0);
                ec_close();
            }
            session_ = false;
            loop_.reset();
            feedback_ns_ = 0;
            RCLCPP_WARN(get_logger(), "Bench finished or faulted; output inhibited, no restart");
            return;
        }
    }

    void control(std::stop_token stop) {
        RCLCPP_INFO(get_logger(), "EtherCAT OP: fresh session, awaiting motor feedback 0x205");
        epoch_ = static_cast<uint32_t>(now_ns()) | 1U;
        nonce_ = epoch_ ^ 0xa531789bU;
        sequence_ = acknowledgement_ = 0;
        feedback_ns_ = 0;
        session_ = false;
        loop_.reset();
        std::array<uint8_t, 6> start{0, 1};
        write32(start.data() + 2, nonce_);
        frame(start.data(), start.size());
        auto next = std::chrono::steady_clock::now();
        auto pending_since = now_ns();
        auto keepalive = now_ns();
        auto previous = now_ns();
        auto report_at = previous;
        const auto finish_at = previous + 10'000'000'000;
        uint64_t exchanges = 0;
        double max_cycle_ms = 0;
        while (!stop.stop_requested() && rclcpp::ok()) {
            if (reset_requested_.exchange(false))
                break;
            const auto current = now_ns();
            if (current >= finish_at) {
                RCLCPP_INFO(get_logger(), "10-second bench limit reached");
                break;
            }
            if (feedback_ns_ && std::abs(velocity_.load()) > 2.0) {
                RCLCPP_ERROR(get_logger(), "Overspeed: stopping bench");
                break;
            }
            if (feedback_ns_ && current - feedback_ns_ > 20'000'000) {
                RCLCPP_ERROR(get_logger(), "Feedback expired: stopping bench");
                break;
            }
            const double dt = (current - previous) * 1e-9;
            max_cycle_ms = std::max(max_cycle_ms, dt * 1000);
            previous = current;
            if (current - pending_since > 20'000'000 && pending_) {
                RCLCPP_ERROR(get_logger(), "Admission timeout: session=%d sequence=%u", session_, sequence_);
                break;
            }
            if (!pending_) {
                if (current - keepalive > 500'000'000) {
                    std::array<uint8_t, 6> message{0, 0x21};
                    write32(message.data() + 2, nonce_);
                    frame(message.data(), message.size());
                    keepalive = current;
                } else {
                    const bool fresh = session_ && feedback_ns_
                                    && current - feedback_ns_ < 20'000'000
                                    && current - last_executor_ns_.load() < 20'000'000;
                    double amps = 0;
                    if (fresh)
                        amps = loop_.update(target_, velocity_.load(), dt, kp_, ki_, limit_);
                    else
                        loop_.reset();
                    const auto raw =
                        static_cast<int16_t>(std::clamp(amps / 3.0 * 16384, -16384.0, 16384.0));
                    std::array<uint8_t, 11> command{0x82, 0xfe, 0xe1};
                    command[3] = static_cast<uint16_t>(raw) >> 8;
                    command[4] = static_cast<uint8_t>(raw);
                    frame(command.data(), command.size());
                }
                pending_since = current;
            }
            write32(tx_.data() + 12, acknowledgement_);
            std::memcpy(ec_slave[1].outputs, tx_.data(), tx_.size());
            ec_send_processdata();
            const int wkc = ec_receive_processdata(10000);
            if (wkc != expected_wkc_) {
                ec_readstate();
                RCLCPP_WARN(get_logger(), "PDO WKC=%d expected=%d", wkc, expected_wkc_);
                RCLCPP_WARN(
                    get_logger(), "Slave state=%x ALerror=%x", ec_slave[1].state,
                    ec_slave[1].ALstatuscode);
                break;
            }
            ++exchanges;
            const auto* input = ec_slave[1].inputs;
            const std::size_t length = input[2] | (std::size_t(input[3]) << 8);
            if (input[0] == 1 && input[1] == 0 && length <= 1023 && read32(input + 4) == epoch_) {
                if (read32(input + 12) == sequence_)
                    pending_ = false;
                const auto received = read32(input + 8);
                if (received != 0 && received != acknowledgement_) {
                    if (received != acknowledgement_ + 1)
                        break;
                    parse(input + 16, length);
                    acknowledgement_ = received;
                }
            }
            connected_.store(session_ && feedback_ns_ && now_ns() - feedback_ns_ < 20'000'000);
            if (current - report_at >= 2'000'000'000) {
                RCLCPP_INFO(
                    get_logger(),
                    "PDO %.1f Hz, max cycle %.3f ms, session=%d feedback_fresh=%d velocity=%.3f "
                    "rad/s",
                    exchanges * 1e9 / (current - report_at), max_cycle_ms, session_,
                    connected_.load(), velocity_.load());
                report_at = current;
                exchanges = 0;
                max_cycle_ms = 0;
            }
            next += std::chrono::milliseconds(1);
            if (std::chrono::steady_clock::now() - next > std::chrono::milliseconds(10)) {
                RCLCPP_WARN(get_logger(), "PDO schedule accumulated >10ms lag");
                break;
            }
            std::this_thread::sleep_until(next);
        }
        zero();
        connected_.store(false);
        loop_.reset();
    }

    static constexpr int expected_wkc_ = 3;
    std::string interface_;
    double target_ = 1, kp_ = .1, ki_ = .05, limit_ = .3;
    evk::SpeedLoop loop_;
    std::array<uint8_t, 8192> iomap_{};
    std::array<uint8_t, 1039> tx_{};
    uint32_t epoch_ = 0, nonce_ = 0, sequence_ = 0, acknowledgement_ = 0;
    int64_t feedback_ns_ = 0;
    bool pending_ = false, session_ = false;
    std::atomic<int64_t> last_executor_ns_{0};
    std::atomic<double> velocity_{0};
    std::atomic<bool> connected_{false}, reset_requested_{false};
    OutputInterface<double> velocity_output_;
    OutputInterface<bool> connected_output_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_service_;
    std::jthread worker_;
};

} // namespace rmcs_core::hardware

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(rmcs_core::hardware::EvkMotorTest, rmcs_executor::Component)
