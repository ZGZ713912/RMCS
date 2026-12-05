#pragma once

#include <algorithm>
#include <cmath>
#include <numbers>
#include <stdexcept>
#include <vector>

#include "controller/chassis/wheel_leg/model/calibration.hpp"

namespace rmcs_core::controller::identification {

inline double response_delta(double beta_deg, int side) {
    const auto& geometry = side == 0 ? chassis::full_vehicle_calibration110::kLeft
                                     : chassis::full_vehicle_calibration110::kRight;
    if (side < 0 || side > 1 || !std::isfinite(beta_deg) || beta_deg < 40. || beta_deg > 110.)
        throw std::invalid_argument("Response beta must be in [40,110]");
    auto upper = std::lower_bound(
        geometry.begin() + 1, geometry.end(), beta_deg,
        [](const auto& knot, double beta) { return knot.beta_deg < beta; });
    if (upper == geometry.end())
        throw std::invalid_argument("Response geometry does not cover beta");
    const auto& low = *(upper - 1);
    return std::lerp(
        low.delta_rad, upper->delta_rad,
        (beta_deg - low.beta_deg) / (upper->beta_deg - low.beta_deg));
}

struct ResponsePose {
    double hip = 0.;
    double beta = 80.;
};

struct ResponseTrial {
    int kind;
    double beta, speed, frequency, amplitude, duration;
    bool validation;

    ResponsePose sample(double time) const {
        const double t = std::clamp(time, 0., duration);
        const double x = t / duration;
        const double envelope = std::pow(std::sin(std::numbers::pi * x), 2);
        if (kind == 0) {
            const double blend = x * x * x * (10. + x * (-15. + 6. * x));
            return {std::copysign(4. * std::numbers::pi, speed) * blend, beta};
        }
        if (kind == 5) {
            const double u = x < .5 ? 2. * x : 2. * (1. - x);
            const double blend = u * u * u * (10. + u * (-15. + 6. * u));
            return {0., 110. - 70. * blend};
        }
        const double phase =
            2. * std::numbers::pi
            * (kind == 3 ? (.1 * t + (frequency - .1) * t * t / (2. * duration)) : frequency * t);
        const double wave = amplitude * envelope * std::sin(phase);
        if (kind == 1)
            return {wave, beta};
        if (kind == 2 || kind == 3)
            return {0., beta + wave};
        return {.15 * envelope * std::sin(phase * .7), beta + wave};
    }
};

inline std::vector<ResponseTrial> response_trials() {
    std::vector<ResponseTrial> trials;
    for (double beta : {50., 80., 105.}) {
        for (double speed : {.2, .6, 1.5, 3.})
            for (double direction : {-1., 1.})
                trials.push_back(
                    {0, beta, direction * speed, 0., 0., 1.875 * 4. * std::numbers::pi / speed,
                     false});
        for (double frequency : {.1, .5, 1., 2., 5., 10.}) {
            const double duration = std::max(2., 3. / frequency);
            trials.push_back(
                {1, beta, 0., frequency, std::min(.15, .5 / (2. * std::numbers::pi * frequency)),
                 duration, false});
            trials.push_back(
                {2, beta, 0., frequency, std::min(4., 10. / (2. * std::numbers::pi * frequency)),
                 duration, false});
        }
    }
    trials.push_back({5, 110., 0., 0., 0., 10., false});
    trials.push_back({3, 80., 0., 10., .1, 12., false});
    trials.push_back({4, 80., 0., .37, 5., 8., true});
    return trials;
}

} // namespace rmcs_core::controller::identification
