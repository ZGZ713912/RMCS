#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <numbers>

namespace rmcs_core::controller::identification {

class WheelLegCommonTurnPlan {
public:
    static constexpr double kPreparationSeconds = 5.;
    static constexpr double kTravelRad = 4. * std::numbers::pi;
    static constexpr std::array<double, 4> kSpeedsRadS{.2, .6, 1.5, std::numbers::pi};

    struct Sample {
        double angle_rad, velocity_rad_s, speed_rad_s, stage_elapsed_s;
        int stage, direction;
    };

    struct Preparation {
        double fraction, rate_s;
    };

    static Preparation preparation(double elapsed_s) {
        const double x = std::clamp(elapsed_s / kPreparationSeconds, 0., 1.);
        return {
            x * x * x * (10. + x * (-15. + 6. * x)),
            30. * x * x * (1. - x) * (1. - x) / kPreparationSeconds};
    }

    static constexpr double rotation_duration_s() {
        double duration = 0.;
        for (const auto speed : kSpeedsRadS)
            duration += 2. * one_way_seconds(speed) + kHoldSeconds;
        return duration;
    }

    static Sample sample(double elapsed_s) {
        double remaining = std::max(0., elapsed_s);
        for (std::size_t i = 0; i < kSpeedsRadS.size(); ++i) {
            const double speed = kSpeedsRadS[i];
            const double one_way = one_way_seconds(speed);
            const int stage = 3 * static_cast<int>(i);
            if (remaining < one_way) {
                const auto motion = turn(remaining, one_way, speed);
                return {motion.angle, motion.velocity, speed, remaining, stage, 1};
            }
            if (remaining < 2. * one_way) {
                const double t = remaining - one_way;
                const auto motion = turn(t, one_way, speed);
                return {kTravelRad - motion.angle, -motion.velocity, speed, t, stage + 1, -1};
            }
            if (remaining < 2. * one_way + kHoldSeconds)
                return {0., 0., speed, remaining - 2. * one_way, stage + 2, 0};
            remaining -= 2. * one_way + kHoldSeconds;
        }
        return {0., 0., 0., 0., -1, 0};
    }

private:
    struct Motion {
        double angle, velocity;
    };

    static constexpr double kRampSeconds = 1.;
    static constexpr double kHoldSeconds = 2.;

    static constexpr double one_way_seconds(double speed) {
        return kTravelRad / speed + kRampSeconds;
    }

    static Motion accelerate(double t, double speed) {
        const double phase = std::numbers::pi * t / kRampSeconds;
        return {
            .5 * speed * (t - kRampSeconds / std::numbers::pi * std::sin(phase)),
            .5 * speed * (1. - std::cos(phase))};
    }

    static Motion turn(double t, double duration, double speed) {
        if (t < kRampSeconds)
            return accelerate(t, speed);
        if (t > duration - kRampSeconds) {
            const auto tail = accelerate(duration - t, speed);
            return {kTravelRad - tail.angle, tail.velocity};
        }
        return {speed * (t - kRampSeconds / 2.), speed};
    }
};

} // namespace rmcs_core::controller::identification
