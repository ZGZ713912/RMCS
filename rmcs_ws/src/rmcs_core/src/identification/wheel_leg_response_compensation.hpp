#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>

#include "controller/chassis/wheel_leg/gas_spring.hpp"

namespace rmcs_core::controller::identification {

struct ResponseCompensationConfig {
    double gain;
    double torque_limit;
    double rate_limit;
};

struct ResponseCompensationOutput {
    bool valid = false;
    std::array<double, 4> requested{}, applied{};
    std::array<bool, 4> limited{};
    std::array<double, 2> beta_deg{};
    std::array<bool, 2> extrapolated{};
};

class ResponseSpringCompensation {
public:
    explicit ResponseSpringCompensation(ResponseCompensationConfig config)
        : config_(config) {
        if (!std::isfinite(config.gain) || config.gain < 0. || config.gain > 1.
            || !std::isfinite(config.torque_limit) || config.torque_limit <= 0.
            || config.torque_limit > 40. || !std::isfinite(config.rate_limit)
            || config.rate_limit <= 0.)
            throw std::invalid_argument("Invalid response spring compensation limits");
    }

    ResponseCompensationOutput
        update(const std::array<double, 4>& position, int side, bool enabled, double dt) {
        ResponseCompensationOutput output;
        if (side < 0 || side > 1 || !std::isfinite(dt) || dt <= 0. || dt > .1) {
            reset();
            return output;
        }
        if (!enabled) {
            reset();
            output.valid = true;
            return output;
        }
        const auto gas = chassis::gas_spring_compensation(position, config_.gain);
        output.beta_deg = gas.beta_deg;
        output.extrapolated = gas.extrapolated;
        if (!gas.valid || !std::isfinite(gas.beta_deg[side])) {
            reset();
            return output;
        }
        for (std::size_t i = 0; i < applied_.size(); ++i) {
            if (static_cast<int>(i / 2) != side) {
                applied_[i] = 0.;
                continue;
            }
            output.requested[i] = gas.torque[i];
            if (!std::isfinite(gas.torque[i])) {
                reset();
                return ResponseCompensationOutput{};
            }
            const double target =
                std::clamp(gas.torque[i], -config_.torque_limit, config_.torque_limit);
            const double step = config_.rate_limit * dt;
            applied_[i] += std::clamp(target - applied_[i], -step, step);
            output.limited[i] = applied_[i] != gas.torque[i];
        }
        output.applied = applied_;
        output.valid = true;
        return output;
    }

    void reset() { applied_.fill(0.); }

private:
    ResponseCompensationConfig config_;
    std::array<double, 4> applied_{};
};

} // namespace rmcs_core::controller::identification
