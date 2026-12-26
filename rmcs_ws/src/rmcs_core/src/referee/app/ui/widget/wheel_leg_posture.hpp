#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <numbers>

#include <eigen3/Eigen/Geometry>
#include <rmcs_description/wheel_leg.hpp>

#include "controller/chassis/wheel_leg/support_observer.hpp"
#include "referee/app/ui/kit/ui_kit.hpp"

namespace rmcs_core::referee::app::ui {

class WheelLegPosture : public kit::Node {
public:
    WheelLegPosture() {
        add_child(left_);
        add_child(right_);
    }

    void update(const rmcs_description::wheel_leg::JointVector& position) noexcept {
        left_.update(position[0], position[1], geometry_[0]);
        right_.update(position[2], position[3], geometry_[1]);
    }

private:
    using LegGeometry = controller::chassis::wheel_leg::ClosedChainLegGeometry;

    static constexpr double kRodWidth = 5.0;
    static constexpr double kHipSpacing = 90.0;
    static constexpr double kHipHeight = 18.0;
    static constexpr double kCapRadius = 1.0;
    static constexpr double kCapStrokeWidth = 3.0;
    static constexpr double kKneeRadius = 2.0;
    static constexpr double kKneeStrokeWidth = 5.0;
    static constexpr double kWheelOuterStrokeWidth = 2.0;
    static constexpr kit::Color kColor = kit::Color::WHITE;

    class Leg : public kit::Node {
    public:
        Leg() {
            hip_cap_.set_radius(kCapRadius);
            hip_cap_.set_stroke_width(kCapStrokeWidth);
            hip_cap_.set_color(kColor);
            hip_cap_.set_visible(false);
            add_child(hip_cap_);

            thigh_.set_stroke_width(kRodWidth);
            thigh_.set_color(kColor);
            thigh_.set_visible(false);
            add_child(thigh_);

            knee_joint_.set_radius(kKneeRadius);
            knee_joint_.set_stroke_width(kKneeStrokeWidth);
            knee_joint_.set_color(kColor);
            knee_joint_.set_visible(false);
            add_child(knee_joint_);

            shank_.set_stroke_width(kRodWidth);
            shank_.set_color(kColor);
            shank_.set_visible(false);
            add_child(shank_);

            wheel_hub_.set_radius(kCapRadius);
            wheel_hub_.set_stroke_width(kCapStrokeWidth);
            wheel_hub_.set_color(kColor);
            wheel_hub_.set_visible(false);
            add_child(wheel_hub_);

            wheel_outer_.set_radii(5.6, 8.0);
            wheel_outer_.set_stroke_width(kWheelOuterStrokeWidth);
            wheel_outer_.set_color(kColor);
            wheel_outer_.set_visible(false);
            add_child(wheel_outer_);
        }

        void update(double hip, double auxiliary, const LegGeometry& geometry) noexcept {
            const auto delta = static_cast<float>(auxiliary - hip);
            const bool valid = std::isfinite(hip) && std::isfinite(delta);
            if (valid) {
                const auto& knots = geometry.delta_rad;
                const auto found = std::lower_bound(knots.begin(), knots.end(), delta);
                const auto upper =
                    std::clamp<std::size_t>(found - knots.begin(), 1, knots.size() - 1);
                const auto lower = upper - 1;
                const auto fraction =
                    std::clamp((delta - knots[lower]) / (knots[upper] - knots[lower]), 0.0f, 1.0f);
                const Eigen::Vector3f wheel_at_reference =
                    geometry.wheel_center_b_m[lower]
                    + fraction
                          * (geometry.wheel_center_b_m[upper] - geometry.wheel_center_b_m[lower])
                    - geometry.hip_origin_b_m;

                // At the v2.0.2 model reference, the 210 mm thigh points rearward.
                const auto angle =
                    std::remainder(hip - geometry.hip_reference_rad, 2.0 * std::numbers::pi);
                const Eigen::AngleAxisf rotation{static_cast<float>(angle), geometry.hip_axis_b};
                const Eigen::Vector3f knee = rotation * Eigen::Vector3f{-0.21f, 0.0f, 0.0f};
                const Eigen::Vector3f axle = rotation * wheel_at_reference;
                draw(knee, axle, std::copysign(1.0, -geometry.hip_origin_b_m.y()));
            }
            shank_.set_visible(valid);
            wheel_hub_.set_visible(valid);
            wheel_outer_.set_visible(valid);
            hip_cap_.set_visible(valid);
            thigh_.set_visible(valid);
            knee_joint_.set_visible(valid);
        }

    private:
        // Mirrored oblique views in the chassis frame. Forward travel recedes toward the dial.
        static kit::Vec2 project(const Eigen::Vector3f& point, double side) noexcept {
            return {
                side * (kHipSpacing - 88.0 * point.x()),
                kHipHeight + 165.0 * (0.42 * point.x() + 0.91 * point.z())};
        }

        void draw(const Eigen::Vector3f& knee, const Eigen::Vector3f& axle, double side) noexcept {
            const kit::Vec2 hip_pos{side * kHipSpacing, kHipHeight};
            const auto knee_pos = project(knee, side);
            const auto axle_pos = project(axle, side);
            hip_cap_.set_pos(hip_pos);
            thigh_.set_points(hip_pos, knee_pos);
            knee_joint_.set_pos(knee_pos);
            shank_.set_points(knee_pos, axle_pos);
            wheel_hub_.set_pos(axle_pos);
            wheel_outer_.set_pos(axle_pos);
        }

        kit::CircleItem hip_cap_{};
        kit::LineItem thigh_{};
        kit::CircleItem knee_joint_{};
        kit::LineItem shank_{};
        kit::CircleItem wheel_hub_{};
        kit::CircleItem wheel_outer_{};
    };

    std::array<LegGeometry, 2> geometry_ = controller::chassis::wheel_leg::recovery_leg_geometry();
    Leg left_;
    Leg right_;
};

} // namespace rmcs_core::referee::app::ui
