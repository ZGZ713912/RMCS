#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>

namespace rmcs_core::controller::chassis::wheel_leg {

struct StepTrack {
    std::size_t id = 0;
    double distance = 0., heading = 0., velocity = 0.;
};

class StepJump {
public:
    void reset() { *this = {}; }

    bool update(double now, bool ready, bool pressed, double command, const StepTrack& step) {
        const bool edge = pressed && !held_;
        held_ = pressed;
        remaining_ = -1.;
        if (!(ready && step.id && std::abs(step.heading) <= .14 && command >= 1.2 && command <= 1.8
              && step.velocity >= 1.2 && step.velocity <= 1.8
              && std::abs(step.velocity - command) <= .2 && std::isfinite(now))) {
            target_ = 0;
            return false;
        }
        const double trigger = trigger_distance(command);
        // Distance from the chassis centre at request time, including the V28 crouch.
        const double latest = trigger - .04;
        const double seconds = (step.distance - latest) / step.velocity;
        if (!(seconds >= 0. && seconds <= 1.)) {
            target_ = 0;
            return false;
        }
        remaining_ = seconds;
        if (target_ != step.id || now > deadline_ || now < accepted_
            || std::abs(command - accepted_command_) > .05)
            target_ = 0;
        if (edge && !target_) {
            target_ = step.id;
            accepted_ = now;
            deadline_ = now + 1.;
            accepted_command_ = command;
        }
        if (!target_ || step.distance > trigger)
            return false;
        target_ = 0;
        remaining_ = -1.;
        return true;
    }

    double remaining() const { return remaining_; }
    bool authorized() const { return target_ != 0; }

private:
    static double trigger_distance(double speed) {
        // Frozen V28 simulation candidates, 20 cm first riser. Hardware calibration pending.
        constexpr std::array distances{.801, .8915, .982, 1.0625, 1.173};
        const double index = (speed - 1.2) / .15;
        const auto i = std::min(static_cast<std::size_t>(index), distances.size() - 2);
        return std::lerp(distances[i], distances[i + 1], index - i);
    }

    bool held_ = true;
    double remaining_ = -1., accepted_ = 0., deadline_ = 0., accepted_command_ = 0.;
    std::size_t target_ = 0;
};

} // namespace rmcs_core::controller::chassis::wheel_leg
