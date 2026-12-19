#pragma once

#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <numbers>
#include <optional>

#include <eigen3/Eigen/Geometry>

namespace rmcs_core::controller::chassis::wheel_leg {

struct StepFront {
    double distance, heading;
};

struct StepEstimate {
    std::size_t generation, count, id;
    double stamp, edge, heading;

    void
        observe(const std::optional<StepFront>& front, std::size_t epoch, double travel, double t) {
        if (!front || std::abs(front->heading) > .14) {
            count = 0;
            return;
        }
        const double measured = travel + front->distance;
        if (count && epoch == generation && t - stamp < .085 && std::abs(edge - measured) < .055
            && std::abs(heading - front->heading) < .08) {
            ++count;
            edge += .4 * (measured - edge);
        } else {
            ++id;
            count = 1;
            edge = measured;
        }
        heading = front->heading;
        generation = epoch;
        stamp = t;
    }
};

// Raw Gemini Max, optical Z in mm. Clockwise portrait on the gimbal.
// Require a common vertical face, lower floor and upper tread across both wheel paths.
inline std::optional<StepFront> step_front(
    const uint8_t* pixels, std::size_t stride, const Eigen::Matrix3d& rotation,
    const Eigen::Vector3d& lens) {
    // Estimate the approach plane from the lower part of the frame. Regress height
    // against forward distance so the two sloped halves of the field share a gate.
    struct Bin {
        int low = 0, high = 0, ground = 0, tread = 0, above = 0;
        double sum = 0.;
    };
    std::array<std::array<Bin, 310>, 4> grid{};
    constexpr double rad = std::numbers::pi / 180.;
    const Eigen::Matrix3d camera =
        rotation * Eigen::AngleAxisd(20. * rad, Eigen::Vector3d::UnitY());
    double n = 0., sx = 0., sz = 0., sxx = 0., sxz = 0.;
    for (int row = 0; row < 480; row += 4) {
        const double y = (row - 239.5) * std::tan(45.3 * rad / 2) / 240.;
        for (int col = 0; col < 640; col += 4) {
            uint16_t mm;
            std::memcpy(&mm, pixels + row * stride + 2 * col, 2);
            if (mm < 250 || mm > 2500)
                continue;
            const double z = (319.5 - col) * std::tan(67.9 * rad / 2) / 320.;
            const Eigen::Vector3d p = lens + camera * Eigen::Vector3d{1., y, z} * (.001 * mm);
            if (!(p.x() > .35 && p.x() < 3.09 && std::abs(p.y()) < .319))
                continue;

            if (p.x() > .92 || std::abs(p.z()) > .16)
                continue;
            ++n;
            sx += p.x();
            sz += p.z();
            sxx += p.x() * p.x();
            sxz += p.x() * p.z();
        }
    }
    if (n < 80 || n * sxx - sx * sx < .001 * n * n)
        return {};
    const double grade = (n * sxz - sx * sz) / (n * sxx - sx * sx);
    const double intercept = (sz - grade * sx) / n;
    if (std::abs(grade) > .11 || std::abs(intercept) > .12)
        return {};
    for (int row = 0; row < 480; ++row) {
        const double y = (row - 239.5) * std::tan(45.3 * rad / 2) / 240.;
        for (int col = 0; col < 640; ++col) {
            uint16_t mm;
            std::memcpy(&mm, pixels + row * stride + 2 * col, 2);
            if (mm < 250 || mm > 2500)
                continue;
            const double z = (319.5 - col) * std::tan(67.9 * rad / 2) / 320.;
            const Eigen::Vector3d p = lens + camera * Eigen::Vector3d{1., y, z} * (.001 * mm);
            if (!(p.x() > .35 && p.x() < 3.09 && std::abs(p.y()) < .319))
                continue;
            auto& b = grid[int((p.y() + .32) / .16)][int(p.x() * 100)];
            const double h = p.z() - intercept - grade * p.x();
            if (std::abs(h) < .035)
                ++b.ground;
            else if ((h > .045 && h < .08) || (h > .12 && h < .155)) {
                ++(h < .1 ? b.low : b.high);
                b.sum += p.x();
            } else if (std::abs(h - .20) < .026)
                ++b.tread;
            else if (h > .235)
                ++b.above;
        }
    }
    std::array<double, 4> faces{};
    for (int side = 0; side < 4; ++side) {
        const auto& strip = grid[side];
        for (int i = 72; i < 248; ++i) {
            int low = 0, high = 0, floor = 0, tread = 0, above = 0;
            double sum = 0.;
            for (int j = i - 2; j <= i + 2; ++j) {
                low += strip[j].low;
                high += strip[j].high;
                sum += strip[j].sum;
            }
            if (low < 14 || high < 14)
                continue;
            for (int j = 5; j <= 18; ++j) {
                floor += strip[i - j].ground;
                tread += strip[i + j].tread;
                above += strip[i + j].above;
            }
            for (int j = 19; j <= 58; ++j)
                above += strip[i + j].above;
            if (floor >= 20 && tread >= 10 && above < 10) {
                faces[side] = sum / (low + high);
                break;
            }
        }
    }
    if (!faces[1] || !faces[2] || (!faces[0] && !faces[3]))
        return {};
    double count = 0., y = 0., x = 0., xy = 0., yy = 0.;
    for (int i = 0; i < 4; ++i)
        if (faces[i]) {
            double offset = (i - 1.5) * .16;
            ++count;
            y += offset;
            x += faces[i];
            xy += offset * faces[i];
            yy += offset * offset;
        }
    const double slope = (count * xy - x * y) / (count * yy - y * y);
    const double center = (x - y * slope) / count;
    for (int i = 0; i < 4; ++i)
        if (faces[i] && std::abs(faces[i] - center - slope * (i - 1.5) * .16) > .025)
            return {};
    return StepFront{center, std::atan(slope)};
}

} // namespace rmcs_core::controller::chassis::wheel_leg
