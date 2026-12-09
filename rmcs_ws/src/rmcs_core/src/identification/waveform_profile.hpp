#pragma once

#include <algorithm>
#include <chrono>
#include <cmath>
#include <numbers>
#include <numeric>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>

#include <rclcpp/node.hpp>

namespace rmcs_core::controller::identification {

inline double read_nonnegative_parameter(
    const rclcpp::Node& node, const std::string& name,
    std::optional<double> default_value = std::nullopt) {
    if (default_value && !node.has_parameter(name))
        return *default_value;

    const auto parameter = node.get_parameter(name);
    const double value = parameter.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER
                           ? static_cast<double>(parameter.as_int())
                           : parameter.as_double();
    if (!std::isfinite(value) || value < 0.0)
        throw std::invalid_argument("Parameter '" + name + "' must be finite and non-negative");
    return value;
}

class WaveformProfile {
    using Clock = std::chrono::steady_clock;

public:
    explicit WaveformProfile(const rclcpp::Node& node, const std::string& prefix = {})
        : waveform_(parse_waveform(node.get_parameter(prefix + "waveform").as_string()))
        , duration_s_(read_nonnegative_parameter(node, prefix + "duration_s"))
        , frequency_(read_sweep(
              node, prefix + "frequency.start_hz", prefix + "frequency.end_hz",
              prefix + "frequency.step_hz"))
        , amplitude_(read_sweep(
              node, prefix + "amplitude.start", prefix + "amplitude.end",
              prefix + "amplitude.step")) {
        if (duration_s_ <= 0.0)
            throw std::invalid_argument("Parameter '" + prefix + "duration_s' must be positive");
        if (!std::isfinite(std::max(frequency_.start, frequency_.end) * duration_s_))
            throw std::invalid_argument("Frequency and duration produce too many cycles");

        if (frequency_.step != 0.0 || amplitude_.step != 0.0) {
            const auto interval = std::chrono::duration<double>{
                read_nonnegative_parameter(node, prefix + "step_duration_s")};
            if (interval >= Clock::duration::max())
                throw std::invalid_argument(
                    "Parameter '" + prefix + "step_duration_s' exceeds the clock range");
            step_duration_ = std::chrono::round<Clock::duration>(interval);
            if (step_duration_ == Clock::duration::zero())
                throw std::invalid_argument(
                    "Parameter '" + prefix + "step_duration_s' is below one clock tick");
        }
        if (waveform_ != Waveform::kSine) {
            const auto ratio_name =
                prefix + (waveform_ == Waveform::kSquare ? "duty_cycle" : "rise_ratio");
            shape_ratio_ = read_nonnegative_parameter(node, ratio_name, 0.5);
            if (shape_ratio_ <= 0.0 || shape_ratio_ >= 1.0)
                throw std::invalid_argument("Parameter '" + ratio_name + "' must be in (0, 1)");
        }
    }

    double duration_s() const { return duration_s_; }
    double peak_amplitude() const { return std::max(amplitude_.start, amplitude_.end); }

    double frequency_hz(Clock::duration elapsed) const {
        if (frequency_.step != 0.0)
            return frequency_.at_step(static_cast<double>(elapsed / step_duration_));
        const auto elapsed_s = std::chrono::duration<double>(elapsed).count();
        return std::lerp(frequency_.start, frequency_.end, elapsed_s / duration_s_);
    }

    double sample(Clock::duration elapsed, double phase_offset_cycles = 0.0) const {
        const auto elapsed_s = std::chrono::duration<double>(elapsed).count();
        if (elapsed_s >= duration_s_)
            return 0.0;

        const double progress = elapsed_s / duration_s_;
        double step_index = 0.0;
        if (step_duration_ != Clock::duration::zero())
            step_index = static_cast<double>(elapsed / step_duration_);

        const double amplitude = amplitude_.step != 0.0
                                   ? amplitude_.at_step(step_index)
                                   : std::lerp(amplitude_.start, amplitude_.end, progress);
        double cycles;
        if (frequency_.step != 0.0) {
            cycles = integrate_frequency_steps(elapsed, step_index);
        } else {
            cycles = elapsed_s * std::midpoint(frequency_.start, frequency_hz(elapsed));
        }
        const double phase = std::fmod(cycles, 1.0) + phase_offset_cycles;
        return amplitude * sample_waveform(phase - std::floor(phase));
    }

private:
    enum class Waveform { kSine, kSquare, kTriangle };

    struct Sweep {
        double start;
        double end;
        double step;

        double at_step(double index) const {
            return std::clamp(
                std::fma(index, step, start), std::min(start, end), std::max(start, end));
        }
    };

    static Waveform parse_waveform(const std::string& name) {
        if (name == "sine")
            return Waveform::kSine;
        if (name == "square")
            return Waveform::kSquare;
        if (name == "triangle")
            return Waveform::kTriangle;
        throw std::invalid_argument("Parameter 'waveform' must be sine, square, or triangle");
    }

    static Sweep read_sweep(
        const rclcpp::Node& node, const std::string& start_name, const std::string& end_name,
        const std::string& step_name) {
        const double start = read_nonnegative_parameter(node, start_name);
        const double end = read_nonnegative_parameter(node, end_name, start);
        const double step = read_nonnegative_parameter(node, step_name, 0.0);
        return {start, end, start == end ? 0.0 : std::copysign(step, end - start)};
    }

    double integrate_frequency_steps(Clock::duration elapsed, double step_index) const {
        const double ramp_steps =
            std::min(step_index, std::ceil((frequency_.end - frequency_.start) / frequency_.step));
        const double last_ramp_frequency = frequency_.at_step(std::max(0.0, ramp_steps - 1.0));
        const double interval_s = std::chrono::duration<double>(step_duration_).count();
        const double time_in_step_s =
            std::chrono::duration<double>(elapsed % step_duration_).count();

        // The frequencies of the completed ramp steps form an arithmetic sequence.
        return (ramp_steps * interval_s) * std::midpoint(frequency_.start, last_ramp_frequency)
             + ((step_index - ramp_steps) * interval_s) * frequency_.end
             + time_in_step_s * frequency_.at_step(step_index);
    }

    double sample_waveform(double phase) const {
        switch (waveform_) {
        case Waveform::kSine: return std::sin(2.0 * std::numbers::pi * phase);
        case Waveform::kSquare: return phase < shape_ratio_ ? 1.0 : -1.0;
        case Waveform::kTriangle:
            if (phase < shape_ratio_)
                return 2.0 * (phase / shape_ratio_) - 1.0;
            return 2.0 * ((1.0 - phase) / (1.0 - shape_ratio_)) - 1.0;
        }
        std::unreachable();
    }

    const Waveform waveform_;
    const double duration_s_;
    const Sweep frequency_;
    const Sweep amplitude_;
    Clock::duration step_duration_{};
    double shape_ratio_ = 0.5;
};

} // namespace rmcs_core::controller::identification
