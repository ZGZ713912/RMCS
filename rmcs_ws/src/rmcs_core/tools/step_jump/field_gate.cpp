#include "wheel_leg/step_geometry.hpp"
#include "wheel_leg/step_jump.hpp"

using namespace rmcs_core::controller::chassis::wheel_leg;

// Offline 30 Hz exposures, 35 ms latency, 1 kHz state machine. Distances are
// used only for evaluation. Press once at the first eligible tick after press_ms.
extern "C" void replay_gate(
    const uint16_t* raw, const float* pose, const float* distance, int frames, int press_ms,
    double* result) {
    StepEstimate estimate{};
    StepJump gate;
    double travel = 0.;
    int frame = -1;
    bool pressed = false;
    for (int tick = 0; tick <= (frames - 1) * 1000 / 30; ++tick) {
        double t = tick * .001;
        int current = tick * 30 / 1000;
        double speed = pose[6 * current + 5];
        travel += speed * .001;
        if (tick >= 35 && frame < (tick - 35) * 30 / 1000) {
            ++frame;
            const float* p = pose + 6 * frame;
            double yaw = std::atan2(p[2], p[3]);
            double q = std::atan2(p[0], p[1]) - 20. * std::numbers::pi / 180.;
            Eigen::AngleAxisd y(yaw, Eigen::Vector3d::UnitZ());
            Eigen::AngleAxisd r(q, Eigen::Vector3d::UnitY());
            Eigen::Vector3d lens =
                y * Eigen::Vector3d{.109 * std::cos(q) + .031 * std::sin(q), .044, p[4]};
            auto front = step_front(
                reinterpret_cast<const uint8_t*>(raw + frame * 640 * 480), 1280,
                (y * r).toRotationMatrix(), lens);
            estimate.observe(front, 1, travel - speed * .035, frame / 30.);
        }
        StepTrack track{};
        if (estimate.count >= 3 && t - estimate.stamp < .10)
            track = {estimate.id, estimate.edge - travel, estimate.heading, speed};
        bool key = press_ms >= 0 && tick >= press_ms && !pressed && gate.remaining() >= 0.;
        pressed |= key;
        if (gate.update(t, true, key, 1.5, track)) {
            result[1] = distance[0] + (distance[frames - 1] - distance[0]) * t * 30 / (frames - 1);
            result[2] = track.distance;
            break;
        }
        if (gate.remaining() >= 0. && result[0] < 0.)
            result[0] = t;
    }
}
