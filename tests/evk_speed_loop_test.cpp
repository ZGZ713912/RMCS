#include <cassert>
#include <cmath>
#include <limits>

#include "hardware/evk/speed_loop.hpp"

int main() {
    rmcs_core::hardware::evk::SpeedLoop loop;
    for (unsigned i = 0; i < 100000; ++i)
        assert(std::abs(loop.update(1, 0, .001, .1, .05, .3)) <= .3);
    loop.reset();
    assert(loop.update(1, 1, .001, .1, .05, .3) == 0);
    assert(loop.update(1, std::numeric_limits<double>::quiet_NaN(), .001, .1, .05, .3) == 0);
    assert(loop.update(1, 0, .02, .1, .05, .3) == 0);
    assert(loop.update(1, 2, .001, .1, .05, .3) < 0);
    loop.reset();
    assert(loop.update(1, 1, .001, .1, .05, .3) == 0);
}
