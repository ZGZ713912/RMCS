#include <chrono>
#include <optional>
#include <stdexcept>

#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/node.hpp>
#include <rmcs_executor/component.hpp>

#include "waveform_profile.hpp"

namespace rmcs_core::controller::identification {

class WaveformGenerator
    : public rmcs_executor::Component
    , public rclcpp::Node {
    using Clock = std::chrono::steady_clock;

public:
    explicit WaveformGenerator()
        : Node(
              get_component_name(),
              rclcpp::NodeOptions{}.automatically_declare_parameters_from_overrides(true))
        , profile_(*this) {
        const auto output_name = get_parameter("output").as_string();
        if (output_name.empty())
            throw std::invalid_argument("Parameter 'output' cannot be empty");

        register_input("/predefined/timestamp", timestamp_);
        register_output(output_name, output_, 0.0);
    }

    void before_updating() override {
        start_time_.reset();
        *output_ = 0.0;
    }

    void update() override {
        if (!start_time_)
            start_time_ = *timestamp_;
        *output_ = profile_.sample(*timestamp_ - *start_time_);
    }

private:
    InputInterface<Clock::time_point> timestamp_;
    OutputInterface<double> output_;

    const WaveformProfile profile_;
    std::optional<Clock::time_point> start_time_;
};

} // namespace rmcs_core::controller::identification

PLUGINLIB_EXPORT_CLASS(
    rmcs_core::controller::identification::WaveformGenerator, rmcs_executor::Component)
