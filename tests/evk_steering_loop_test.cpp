#include <cassert>
#include <cmath>
#include <limits>

#include "hardware/evk/steering_loop.hpp"

int main() {
    rmcs_core::hardware::evk::SteeringLoop loop;
    const auto update = [&](double angle, double velocity, double dt) {
        return loop.update(.5, angle, velocity, dt, 30, .15, 0, 1, .3);
    };
    assert(std::abs(update(0, 0, .001) - .15 / .741) < 1e-12);
    assert(update(.5, 0, .001) == 0);
    assert(update(.6, 0, .001) < 0);
    assert(std::abs(update(0, -10, .001)) <= .3);
    assert(update(0, 0, .02) == 0);
    assert(update(std::numeric_limits<double>::quiet_NaN(), 0, .001) == 0);
    loop.reset();
    assert(update(.5, 0, .001) == 0);
}
