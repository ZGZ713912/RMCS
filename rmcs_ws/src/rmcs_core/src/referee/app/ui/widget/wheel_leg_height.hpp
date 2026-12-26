#pragma once

#include <algorithm>
#include <array>
#include <charconv>
#include <chrono>
#include <cmath>
#include <numbers>
#include <string_view>

#include "referee/app/ui/kit/ui_kit.hpp"

namespace rmcs_core::referee::app::ui {

class WheelLegHeight : public kit::Node {
public:
    WheelLegHeight() {
        // The frame shares the status ring's centre at the three o'clock position.
        constexpr double half_span_deg = 3.0;
        constexpr double angle = half_span_deg * std::numbers::pi / 180.0;
        for (int i = 0; i < 2; ++i) {
            auto& arc = arcs_[i];
            arc.set_radius(i == 0 ? kInnerRadius : kOuterRadius);
            arc.set_midpoint_span(90.0, half_span_deg);
            arc.set_stroke_width(2.0);
            add_child(arc);

            const double x = std::cos(angle);
            const double y = i == 0 ? std::sin(angle) : -std::sin(angle);
            edges_[i].set_points(
                {kInnerRadius * x, kInnerRadius * y}, {kOuterRadius * x, kOuterRadius * y});
            add_child(edges_[i]);
        }
        unit_.set_pos(kRadius + 24.0, 5.0);
        add_child(unit_);
        for (auto& number : numbers_) {
            number.set_vertical_center(true);
            number.set_letter_spacing(0.23);
            number.set_align(kit::TextAlign::CENTER);
            add_child(number);
        }
        for (int i = -2; i <= 2; ++i) {
            auto& tick = ticks_[i + 2];
            tick.set_points({i % 2 == 0 ? 358.0 : 364.0, 0.0}, {370.0, 0.0});
            tick.set_rotation_rad(i * kPitchRad / 2.0);
            tick.set_stroke_width(i == 0 ? 4.0 : 2.0);
            tick.set_color(i == 0 ? kit::Color::CYAN : kit::Color::WHITE);
            add_child(tick);
        }
    }

    void update(double height, kit::Clock::time_point now) noexcept {
        const bool valid = std::isfinite(height) && height > 0.0;
        set_visible(valid);
        if (!valid) {
            selected_ = -1;
            return;
        }

        // The knob can command intermediate heights. Keep the exact setpoint in the active row.
        int index = 1;
        if (height < (kHeights[0] + kHeights[1]) / 2.0)
            index = 0;
        else if (height > (kHeights[1] + kHeights[2]) / 2.0)
            index = 2;
        if (selected_ != index) {
            start_ = selected_ < 0 ? index : position_;
            selected_ = index;
            changed_at_ = now;
        }
        const double elapsed = std::chrono::duration<double>(now - changed_at_).count();
        const double t = std::clamp(elapsed / 0.24, 0.0, 1.0);
        position_ = std::lerp(start_, static_cast<double>(index), t * t * (3.0 - 2.0 * t));

        for (int i = 0; i < 3; ++i) {
            auto& number = numbers_[i];
            const double offset = std::remainder(i - position_, 3.0);
            const double focus = std::max(0.0, 1.0 - std::abs(offset));
            const double angle = offset * kPitchRad;
            number.set_pos(kNumberRadius * std::cos(angle), kNumberRadius * std::sin(angle));
            number.set_rotation_rad(angle);
            number.set_font_height(11.0 + 3.0 * focus);
            const double value = i == index ? height : kHeights[i];
            const int cm = static_cast<int>(std::floor(value * 100.0 + 1e-9));
            if (cm != centimetres_[i]) {
                char text[8];
                const auto [end, error] =
                    std::to_chars(text, text + sizeof(text), cm / 100.0, std::chars_format::fixed, 2);
                if (error == std::errc{}) {
                    number.set_text(std::string_view{text, static_cast<size_t>(end - text)});
                    centimetres_[i] = cm;
                }
            }
            number.set_stroke_width(focus > 0.5 ? 2.0 : 1.0);
            number.set_visible(std::abs(offset) < 1.35);
        }
    }

private:
    // Low, nominal and high commands in the wheel-leg infantry configurations, in metres.
    static constexpr std::array<double, 3> kHeights{0.23, 0.30, 0.42};
    static constexpr double kPitchRad = 7.0 * std::numbers::pi / 180.0;

    static constexpr double kRadius = 316.0;
    static constexpr double kNumberRadius = kRadius - 7.0;
    static constexpr double kInnerRadius = kRadius - 40.0;
    static constexpr double kOuterRadius = kRadius + 38.0;

    std::array<kit::ArcItem, 2> arcs_{};
    std::array<kit::LineItem, 2> edges_{};
    kit::NativeLabel unit_{"m", 14.0};
    std::array<kit::VectorText<5>, 3> numbers_{};
    std::array<int, 3> centimetres_{};
    std::array<kit::LineItem, 5> ticks_{};
    int selected_ = -1;
    double start_ = 0.0;
    double position_ = 0.0;
    kit::Clock::time_point changed_at_{};
};

} // namespace rmcs_core::referee::app::ui
