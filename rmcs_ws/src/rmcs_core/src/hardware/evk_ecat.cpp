#include <algorithm>
#include <atomic>
#include <chrono>
#include <deque>
#include <memory>
#include <mutex>
#include <span>
#include <stdexcept>

#include <librmcs/board/evk_ecat.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rmcs_executor/component.hpp>
#include <rmcs_msgs/can_interface.hpp>

namespace rmcs_core::hardware {

class EvkEcat
    : public rmcs_executor::Component
    , public rclcpp::Node
    , public librmcs::board::EvkEcat::Callback {
public:
    EvkEcat()
        : Node(
              get_component_name(),
              rclcpp::NodeOptions{}.automatically_declare_parameters_from_overrides(true)) {
        register_input("/evk/enabled", enabled_, false);
        register_input("/evk/reset", reset_, false);
        register_output("/evk/can", can_);
        register_output("/evk/connected", connected_, false);
        register_output("/evk/receive_overflow", receive_overflow_, false);
        can_->read = [this](rmcs_msgs::CanFrame& frame) {
            const std::scoped_lock lock{receive_mutex_};
            if (receive_queue_.empty() || inhibited_.load())
                return false;
            frame = receive_queue_.front();
            receive_queue_.pop_front();
            return true;
        };
        can_->write = [this](const rmcs_msgs::CanFrame& frame) {
            const std::scoped_lock lock{board_mutex_};
            if (!transmit_enabled_.load() || inhibited_.load() || !board_->connected()
                || now_ns() - heartbeat_ns_.load() > 20'000'000)
                return false;
            if (frame.size > 8 || (frame.remote && frame.size != 0)
                || frame.id > (frame.extended ? 0x1fffffffU : 0x7ffU))
                return false;
            board_->start_transmit().can_transmit({
                .can_id = frame.id,
                .can_data = std::span{frame.data}.first(frame.size),
                .is_extended_can_id = frame.extended,
                .is_remote_transmission = frame.remote,
            });
            return board_->connected();
        };
        const auto cycle = get_parameter("cycle_us").as_int();
        if (cycle < 100 || cycle > 10'000)
            throw std::invalid_argument{"cycle_us must be in [100, 10000]"};
        board_ = std::make_unique<librmcs::board::EvkEcat>(
            librmcs::board::EthercatOptions{
                .interface = get_parameter("interface").as_string(),
                .cycle_us = static_cast<uint32_t>(cycle),
            },
            *this);
    }

    ~EvkEcat() override {
        inhibited_.store(true);
        const std::scoped_lock lock{board_mutex_};
        board_.reset();
    }

    void update() override {
        const std::scoped_lock board_lock{board_mutex_};
        heartbeat_ns_.store(now_ns());
        const bool enabled = enabled_.ready() && *enabled_;
        if (board_ && !board_->connected())
            inhibited_.store(true);
        // Disarming closes the session instead of draining old queued commands.
        if (transmit_enabled_.load() && !enabled)
            inhibited_.store(true);
        if (reset_.ready() && *reset_) {
            // Reset is terminal: close the session and discard queued traffic.
            // Recreate the component to reconnect; never automatically rearm.
            inhibited_.store(true);
            board_.reset();
            const std::scoped_lock lock{receive_mutex_};
            receive_queue_.clear();
        }
        if (inhibited_.load() && board_)
            board_.reset();
        transmit_enabled_.store(enabled && !inhibited_.load());
        *connected_ = !inhibited_.load() && board_ && board_->connected();
        *receive_overflow_ = overflow_.load();
    }

private:
    static int64_t now_ns() {
        return std::chrono::duration_cast<std::chrono::nanoseconds>(
                   std::chrono::steady_clock::now().time_since_epoch())
            .count();
    }

    void can_receive_callback(const librmcs::data::CanDataView& value) override {
        if (inhibited_.load() || value.is_fdcan || value.can_data.size() > 8)
            return;
        const std::scoped_lock lock{receive_mutex_};
        if (receive_queue_.size() == 256) {
            overflow_.store(true);
            inhibited_.store(true);
            return;
        }
        rmcs_msgs::CanFrame frame{
            .id = value.can_id,
            .size = static_cast<uint8_t>(value.can_data.size()),
            .extended = value.is_extended_can_id,
            .remote = value.is_remote_transmission,
        };
        std::copy(value.can_data.begin(), value.can_data.end(), frame.data.begin());
        receive_queue_.push_back(frame);
    }

    InputInterface<bool> enabled_;
    InputInterface<bool> reset_;
    OutputInterface<rmcs_msgs::CanInterface> can_;
    OutputInterface<bool> connected_;
    OutputInterface<bool> receive_overflow_;
    std::atomic<bool> transmit_enabled_{false};
    std::atomic<bool> inhibited_{false};
    std::atomic<bool> overflow_{false};
    std::atomic<int64_t> heartbeat_ns_{0};
    std::mutex receive_mutex_;
    std::mutex board_mutex_;
    std::deque<rmcs_msgs::CanFrame> receive_queue_;
    // Destroy the board before callback-accessed storage.
    std::unique_ptr<librmcs::board::EvkEcat> board_;
};

} // namespace rmcs_core::hardware

PLUGINLIB_EXPORT_CLASS(rmcs_core::hardware::EvkEcat, rmcs_executor::Component)
