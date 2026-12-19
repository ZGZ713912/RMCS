#include <cassert>
#include <iostream>
#include <vector>

#include "wheel_leg/step_geometry.hpp"
#include "wheel_leg/step_jump.hpp"

using namespace rmcs_core::controller::chassis::wheel_leg;

static std::optional<StepFront> scene(double distance, double height, double slope) {
    std::vector<uint16_t> pixels(640 * 480);
    constexpr double rad = std::numbers::pi / 180.;
    const Eigen::Vector3d lens{.109489, .044013, .514216};
    for (int row = 0; row < 480; ++row)
        for (int col = 0; col < 640; ++col) {
            double y = (row - 239.5) / 240 * std::tan(45.3 * rad / 2);
            double z = (319.5 - col) / 320 * std::tan(67.9 * rad / 2);
            double x = std::cos(20 * rad) + z * std::sin(20 * rad);
            double down = std::sin(20 * rad) - z * std::cos(20 * rad);
            if (down <= 0.)
                continue;
            double face = (distance - lens.x() + slope * lens.y()) / (x - slope * y);
            double depth = std::min(lens.z() / down, std::max(face, (lens.z() - height) / down));
            if (depth <= 2.5)
                pixels[row * 640 + col] = std::lround(depth * 1000);
        }
    return step_front(
        reinterpret_cast<uint8_t*>(pixels.data()), 1280, Eigen::Matrix3d::Identity(), lens);
}

int main() {
    for (double distance : {.95, .982, 1.4, 2., 2.4}) {
        auto f = scene(distance, .20, .06);
        std::cerr << distance << " m -> " << (f ? f->distance : 0.) << " m\n";
        assert(f && std::abs(f->distance - distance) < .012 && std::abs(f->heading - .06) < .03);
    }
    for (double h : {0., .05, .10, .28, .40})
        assert(!scene(1.2, h, 0.));
    StepJump gate;
    auto advance = [&](double t, double d, bool b, double speed = 1.5, double heading = 0.,
                       std::size_t id = 1, bool ready = true) {
        return gate.update(t, ready, b, 1.5, {id, d, heading, speed});
    };
    assert(!advance(0., 2.6, false));
    assert(!advance(.01, 2.5, true));
    assert(!advance(.2, 2.2, true) && !gate.authorized());
    assert(!advance(.4, 1.9, false));
    assert(!advance(.5, 1.75, true) && gate.authorized());
    assert(advance(1.02, .97, false));
    assert(!advance(1.03, .955, false));
    assert(!advance(1.05, .93, true));
    for (int i = 0; i < 7; ++i) {
        gate.reset();
        assert(!advance(0., 1.8, true) && !gate.authorized());
        assert(!advance(.1, 1.7, false));
        assert(!advance(.2, 1.55, true) && gate.authorized());
        assert(!advance(
            .3, 1.4, false,
            i == 0   ? .9
            : i == 1 ? 2.
                     : 1.5,
            i == 2 ? .3 : 0.,
            i == 3   ? 2
            : i == 4 ? 0
                     : 1,
            i != 5));
        if (i == 6)
            gate.reset();
        assert(!advance(.58, .98, false));
    }
    assert(!advance(1., 1.2, false));
    assert(advance(1.16, .96, true));
    assert(!advance(1.17, .95, true));
    assert(!advance(2., 1.9, false));
    assert(!advance(2.1, 1.8, true));
    assert(!advance(3.2, .96, false));
    std::cout << "OK\n";
}
