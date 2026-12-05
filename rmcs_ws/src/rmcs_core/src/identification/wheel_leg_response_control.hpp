#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <stdexcept>

#include "controller/chassis/wheel_leg/joint_pd.hpp"

namespace rmcs_core::controller::identification {

struct ResponseDeploymentContract {
    static constexpr std::uint64_t executor_hz = 1000;
    static constexpr std::uint64_t reference_divisor = 20;
    static constexpr std::uint64_t pd_divisor = 5;
    static constexpr double kp = 80.;
    static constexpr double kd = 1.5;
    static constexpr double torque_limit = 40.;
};

struct ResponseTorque {
    double pd = 0.;
    double compensation = 0.;
    double total = 0.;
    double limited = 0.;
    bool saturated = false;
};

inline ResponseTorque
    response_torque(double target, double position, double velocity, double compensation) {
    if (!std::isfinite(target) || !std::isfinite(position) || !std::isfinite(velocity)
        || !std::isfinite(compensation))
        throw std::invalid_argument("Nonfinite response control input");
    ResponseTorque result;
    result.pd = chassis::wheel_leg::joint_pd_torque(
        target, position, velocity, ResponseDeploymentContract::kp, ResponseDeploymentContract::kd);
    result.compensation = compensation;
    result.total = result.pd + result.compensation;
    if (!std::isfinite(result.total))
        throw std::invalid_argument("Response torque overflow");
    result.limited = std::clamp(
        result.total, -ResponseDeploymentContract::torque_limit,
        ResponseDeploymentContract::torque_limit);
    result.saturated = result.total != result.limited;
    return result;
}

class ResponseControlClock {
public:
    struct Step {
        bool reference = false;
        bool pd = false;
    };

    Step update(std::uint64_t tick) {
        if (started_ && tick <= last_tick_)
            throw std::invalid_argument("Response clock must advance monotonically");
        const bool reference =
            !started_ || tick - reference_tick_ >= ResponseDeploymentContract::reference_divisor;
        const bool pd = !started_ || tick - pd_tick_ >= ResponseDeploymentContract::pd_divisor;
        if (reference)
            reference_tick_ = tick;
        if (pd)
            pd_tick_ = tick;
        last_tick_ = tick;
        started_ = true;
        return {reference, pd};
    }

    void reset() { *this = ResponseControlClock{}; }

private:
    bool started_ = false;
    std::uint64_t last_tick_ = 0, reference_tick_ = 0, pd_tick_ = 0;
};

struct ResponseThermalLimits {
    double temperature_stop;
    double high_torque_nm;
    double high_torque_seconds;
    double small_angle_deg;
    double small_angle_seconds;
    double torque_squared_seconds;

    bool valid() const {
        for (const auto value : std::array{
                 temperature_stop, high_torque_nm, high_torque_seconds, small_angle_deg,
                 small_angle_seconds, torque_squared_seconds})
            if (!std::isfinite(value) || value <= 0.)
                return false;
        return high_torque_nm <= ResponseDeploymentContract::torque_limit;
    }
};

class ResponseThermalGuard {
public:
    enum class Stop { kNone, kInvalidFeedback, kTemperature, kHighTorque, kSmallAngle, kDose };

    explicit ResponseThermalGuard(ResponseThermalLimits limits)
        : limits_(limits) {
        if (!limits.valid())
            throw std::invalid_argument("Response thermal limits must be explicitly configured");
    }

    Stop update(double dt, double beta_deg, double torque, double mos, double rotor) {
        if (stop_ != Stop::kNone)
            return stop_;
        if (!std::isfinite(dt) || dt <= 0. || dt > .1 || !std::isfinite(beta_deg)
            || !std::isfinite(torque) || !std::isfinite(mos) || !std::isfinite(rotor))
            return stop_ = Stop::kInvalidFeedback;
        if (std::max(mos, rotor) >= limits_.temperature_stop)
            return stop_ = Stop::kTemperature;
        high_torque_seconds_ =
            std::abs(torque) >= limits_.high_torque_nm ? high_torque_seconds_ + dt : 0.;
        if (beta_deg <= limits_.small_angle_deg)
            small_angle_seconds_ += dt;
        dose_ += torque * torque * dt;
        if (high_torque_seconds_ >= limits_.high_torque_seconds)
            stop_ = Stop::kHighTorque;
        else if (small_angle_seconds_ >= limits_.small_angle_seconds)
            stop_ = Stop::kSmallAngle;
        else if (dose_ >= limits_.torque_squared_seconds)
            stop_ = Stop::kDose;
        return stop_;
    }

    double dose() const { return dose_; }
    double small_angle_seconds() const { return small_angle_seconds_; }
    Stop stop() const { return stop_; }

private:
    ResponseThermalLimits limits_;
    Stop stop_ = Stop::kNone;
    double high_torque_seconds_ = 0., small_angle_seconds_ = 0., dose_ = 0.;
};

} // namespace rmcs_core::controller::identification
