#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <numbers>
#include <string>

#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/node.hpp>
#include <rmcs_executor/component.hpp>
#include <rmcs_msgs/switch.hpp>
#include <rmcs_utility/rclcpp/node_mixin.hpp>

#include "controller/chassis/wheel_leg/joint_solver.hpp"
#include "identification/wheel_leg_encoder_unwrap.hpp"
#include "identification/wheel_leg_response_compensation.hpp"
#include "identification/wheel_leg_response_control.hpp"
#include "identification/wheel_leg_response_plan.hpp"
#include "identification/wheel_leg_response_session.hpp"

namespace rmcs_core::controller::identification {

class WheelLegResponseController
    : public rmcs_executor::Component
    , public rclcpp::Node
    , public rmcs_utility::NodeMixin {
public:
    WheelLegResponseController()
        : Node{get_component_name(), node::options()}
        , compensation_(
              {get_parameter("spring_gain").as_double(),
               get_parameter("spring_limit_nm").as_double(),
               get_parameter("spring_rate_nm_s").as_double()}) {
        side_ = static_cast<int>(get_parameter("side").as_int());
        const auto fixture = get_parameter("fixture").as_string();
        if (side_ < 0 || side_ > 1 || (fixture != "horizontal" && fixture != "vertical"))
            throw std::invalid_argument("Invalid response side or fixture");
        approved_ = get_parameter("safety_reviewed").as_bool();
        timeout_ = get_parameter("feedback_timeout_s").as_double();
        move_seconds_ = get_parameter("transition_seconds").as_double();
        tolerance_ = get_parameter("prepare_tolerance_rad").as_double();
        cooldown_temperature_ = get_parameter("cooldown_temperature_c").as_double();
        thermal_ = {
            get_parameter("temperature_stop_c").as_double(),
            get_parameter("high_torque_nm").as_double(),
            get_parameter("high_torque_seconds").as_double(),
            get_parameter("small_angle_deg").as_double(),
            get_parameter("small_angle_seconds").as_double(),
            get_parameter("torque_squared_seconds").as_double()};
        if (approved_
            && (!thermal_.valid() || !std::isfinite(cooldown_temperature_)
                || cooldown_temperature_ <= 0.
                || cooldown_temperature_ >= thermal_.temperature_stop))
            throw std::invalid_argument("Thermal limits require explicit safety review");
        if (!std::isfinite(timeout_) || timeout_ <= 0. || timeout_ > .05
            || !std::isfinite(move_seconds_) || move_seconds_ < 2. || !std::isfinite(tolerance_)
            || tolerance_ <= 0. || tolerance_ > .2)
            throw std::invalid_argument("Invalid response timing or tolerance");
        session_config_ = {
            get_parameter("prepare_timeout_s").as_double(),
            get_parameter("settle_seconds").as_double(),
            1.,
            get_parameter("unload_timeout_s").as_double(),
            get_parameter("cooldown_seconds").as_double(),
            get_parameter("cooldown_timeout_s").as_double(),
            std::max(1., cooldown_temperature_)};
        if (approved_)
            for (auto& guard : guards_)
                guard = std::make_unique<ResponseThermalGuard>(thermal_);
        trials_ = response_trials();
        start_trial_ = static_cast<std::size_t>(get_parameter("start_trial").as_int());
        end_trial_ = static_cast<std::size_t>(get_parameter("end_trial").as_int());
        if (start_trial_ > end_trial_ || end_trial_ >= trials_.size())
            throw std::invalid_argument("Invalid response trial interval");
        trial_ = start_trial_;
        new_session();
        register_input("/predefined/update_count", tick_);
        register_input("/predefined/update_rate", rate_);
        register_input("/remote/switch/left", left_);
        register_input("/remote/switch/right", right_);
        register_input("/wheel_leg/dr16_fresh", remote_);
        register_input("/wheel_leg/dm_control_ready", ready_);
        register_output("/wheel_leg/enable_request", enable_, false);
        register_output("/chassis/reset_count", reset_count_, std::size_t{0});
        register_output("/wheel_leg/identification/selected_side", selected_, side_);
        register_output("/wheel_leg/identification/wheel_only", wheels_, false);
        register_output("/wheel_leg/response/phase", phase_, 0);
        register_output("/wheel_leg/response/fault", fault_output_, 0);
        register_output("/wheel_leg/response/trial", trial_output_, 0);
        register_output("/wheel_leg/response/fixture", fixture_, fixture == "vertical" ? 1 : 0);
        register_output("/wheel_leg/response/capture", capture_, false);
        register_output("/wheel_leg/response/validation", validation_, false);
        register_output("/wheel_leg/response/kind", kind_, 0);
        register_output("/wheel_leg/response/elapsed", elapsed_, 0.);
        register_output("/wheel_leg/response/kp", kp_output_, ResponseDeploymentContract::kp);
        register_output("/wheel_leg/response/kd", kd_output_, ResponseDeploymentContract::kd);
        register_output("/wheel_leg/response/pd_hz", pd_hz_, 200.);
        register_output("/wheel_leg/response/reference_hz", reference_hz_, 50.);
        register_output(
            "/wheel_leg/response/spring_gain", gain_output_,
            get_parameter("spring_gain").as_double());
        register_output("/wheel_leg/response/beta", beta_output_, 0.);
        register_output("/wheel_leg/response/spring_extrapolated", extrapolated_, false);
        register_output("/wheel_leg/response/reference_ns", reference_ns_, std::uint64_t{0});
        register_output("/wheel_leg/response/pd_start_ns", pd_start_, std::uint64_t{0});
        register_output("/wheel_leg/response/pd_end_ns", pd_end_, std::uint64_t{0});
        register_output("/wheel_leg/response/scheduled_ns", scheduled_ns_, std::uint64_t{0});
        register_input("/predefined/timestamp", scheduled_);
        for (std::size_t i = 0; i < 6; ++i) {
            const auto prefix = std::string{"/wheel_leg/"} + chassis::kMotorNames[i];
            register_input(prefix + "/angle", angle_[i]);
            register_input(prefix + "/velocity", velocity_[i]);
            register_input(prefix + "/torque", measured_torque_[i]);
            register_input(prefix + "/max_torque", cap_[i]);
            register_input(prefix + "/feedback_steady_ns", stamp_[i]);
            register_output(prefix + "/control_torque", torque_[i], 0.);
            if (i >= 4)
                continue;
            register_input(prefix + "/feedback_sequence", sequence_[i]);
            register_input(prefix + "/angle_wrap_span", span_[i]);
            register_input(prefix + "/temperature_mos", mos_[i]);
            register_input(prefix + "/temperature_rotor", rotor_[i]);
            const auto out = std::string{"/wheel_leg/response/"} + chassis::kMotorNames[i];
            register_output(out + "/position", q_out_[i], 0.);
            register_output(out + "/target", target_out_[i], 0.);
            register_output(out + "/pd", pd_out_[i], 0.);
            register_output(out + "/spring_requested", spring_requested_[i], 0.);
            register_output(out + "/spring_applied", spring_applied_[i], 0.);
            register_output(out + "/total_prelimit", total_out_[i], 0.);
            register_output(out + "/dose", dose_[i], 0.);
            register_output(out + "/limited", limited_[i], false);
        }
        constexpr std::array names{
            "/gimbal/yaw", "/gimbal/pitch", "/gimbal/left_friction", "/gimbal/right_friction",
            "/gimbal/bullet_feeder"};
        for (std::size_t i = 0; i < names.size(); ++i)
            register_output(std::string{names[i]} + "/control_torque", auxiliary_[i], 0.);
    }

    void update() override {
        if (*rate_ != ResponseDeploymentContract::executor_hz)
            throw std::invalid_argument("Response requires 1000 Hz executor");
        const auto now = now_ns();
        const double dt = last_ns_ ? static_cast<double>(now - last_ns_) * 1e-9 : .001;
        last_ns_ = now;
        const bool down = *left_ == rmcs_msgs::Switch::DOWN && *right_ == rmcs_msgs::Switch::DOWN;
        if (down && !was_down_)
            ++*reset_count_;
        was_down_ = down;
        if (approved_ && !*remote_ && session_->drive_requested()) {
            fault_latched_ = true;
            *fault_output_ = 103;
        }
        if (!approved_ || down || !*remote_) {
            stop_outputs();
            session_->reset_motion();
            clock_.reset();
            if (down && !fault_latched_) {
                trial_ = start_trial_;
                new_session();
            }
            publish();
            return;
        }
        if (fault_latched_) {
            stop_outputs();
            publish();
            return;
        }
        bool valid = true;
        for (int i = 2 * side_; i < 2 * side_ + 2; ++i) {
            valid &= *stamp_[i] > 0 && *stamp_[i] <= now && (now - *stamp_[i]) * 1e-9 < timeout_
                  && std::isfinite(*angle_[i]) && std::isfinite(*velocity_[i])
                  && std::isfinite(*measured_torque_[i]) && std::isfinite(*cap_[i]) && *cap_[i] > 0.
                  && std::isfinite(*mos_[i]) && std::isfinite(*rotor_[i])
                  && std::isfinite(*span_[i]) && std::abs(*span_[i] - 2. * std::numbers::pi) < 1e-6;
            if (!valid)
                break;
            if (*sequence_[i] != last_sequence_[i]) {
                const bool tracked = encoders_[i].valid();
                const bool anchored = encoders_[i].update(*angle_[i], *span_[i]);
                if (tracked && anchored)
                    valid = false;
                last_sequence_[i] = *sequence_[i];
            }
            q_[i] =
                -encoders_[i].value() + chassis::full_vehicle_calibration110::kLegModelOffsets[i];
            dq_[i] = -*velocity_[i];
            *q_out_[i] = q_[i];
        }
        const int h = 2 * side_, k = h + 1;
        if (valid && !aligned_) {
            const double sign = side_ == 0 ? 1. : -1.;
            branch_ =
                2. * std::numbers::pi
                * std::nearbyint(
                    (q_[h] + sign * response_delta(80., side_) - q_[k]) / (2. * std::numbers::pi));
            aligned_ = true;
        }
        q_[k] += branch_;
        *q_out_[k] = q_[k];
        const auto gas = chassis::gas_spring_compensation({q_[0], q_[1], q_[2], q_[3]}, 0.);
        *beta_output_ = gas.beta_deg[side_];
        *extrapolated_ = gas.extrapolated[side_];
        valid &= gas.valid && std::isfinite(gas.beta_deg[side_]) && gas.beta_deg[side_] >= 40.
              && gas.beta_deg[side_] <= 110.;
        bool thermal_stop = false;
        for (int i = h; i <= k && valid; ++i) {
            const double exposure = std::copysign(
                std::max(std::abs(*torque_[i]), std::abs(*measured_torque_[i])), *torque_[i]);
            const auto reason =
                guards_[i - h]->update(dt, gas.beta_deg[side_], exposure, *mos_[i], *rotor_[i]);
            thermal_stop |= reason != ResponseThermalGuard::Stop::kNone;
            *dose_[i] = guards_[i - h]->dose();
        }
        const bool request =
            *left_ == rmcs_msgs::Switch::MIDDLE && *right_ == rmcs_msgs::Switch::MIDDLE;
        const bool prepared = session_->elapsed() >= move_seconds_
                           && std::abs(q_[h] - target_[h]) < tolerance_
                           && std::abs(q_[k] - target_[k]) < tolerance_ && std::abs(dq_[h]) < .1
                           && std::abs(dq_[k]) < .1;
        const bool unloaded = gas.beta_deg[side_] >= 75. && gas.beta_deg[side_] <= 110.
                           && std::abs(dq_[h]) < .1 && std::abs(dq_[k]) < .1
                           && std::abs(*measured_torque_[h]) < 5.
                           && std::abs(*measured_torque_[k]) < 5. && std::abs(*torque_[h]) < 5.
                           && std::abs(*torque_[k]) < 5.;
        const auto previous = session_->phase();
        session_->update(
            dt, request, false,
            {valid, *ready_, thermal_stop, prepared, unloaded,
             std::max({*mos_[h], *mos_[k], *rotor_[h], *rotor_[k]})});
        const auto phase = session_->phase();
        if (phase == ResponseSession::Phase::kFault || thermal_stop || !valid) {
            fault_latched_ = true;
            *fault_output_ = thermal_stop ? 100
                           : !valid       ? 101
                                          : static_cast<int>(session_->fault());
            stop_outputs();
            publish();
            return;
        }
        if (phase != previous) {
            transition_from_ = {q_[h], gas.beta_deg[side_]};
            if (phase == ResponseSession::Phase::kPrepare)
                origin_ = q_[h];
            clock_.reset();
        }
        if (phase == ResponseSession::Phase::kComplete && trial_ < end_trial_) {
            ++trial_;
            new_session();
        }
        if (!session_->drive_requested()) {
            stop_outputs();
            clock_.reset();
            publish();
            return;
        }
        *enable_ = true;
        const auto step = clock_.update(*tick_);
        if (step.reference) {
            ResponsePose pose;
            if (phase == ResponseSession::Phase::kCapture) {
                pose = trials_[trial_].sample(session_->elapsed());
                pose.hip += origin_;
            } else if (
                phase == ResponseSession::Phase::kPrepare
                || phase == ResponseSession::Phase::kUnload) {
                const double x = std::clamp(session_->elapsed() / move_seconds_, 0., 1.);
                const double blend = x * x * x * (10. + x * (-15. + 6. * x));
                pose = {
                    transition_from_.hip,
                    std::lerp(
                        transition_from_.beta,
                        phase == ResponseSession::Phase::kUnload ? 105. : trials_[trial_].beta,
                        blend)};
            } else {
                pose = {q_[h], gas.beta_deg[side_]};
            }
            target_[h] = pose.hip;
            target_[k] = pose.hip + (side_ == 0 ? 1. : -1.) * response_delta(pose.beta, side_);
            *reference_ns_ = now;
        }
        if (step.pd) {
            *pd_start_ = now_ns();
            if (phase == ResponseSession::Phase::kArming) {
                for (auto& torque : torque_)
                    *torque = 0.;
                *pd_end_ = now_ns();
                publish();
                return;
            }
            const auto spring =
                compensation_.update({q_[0], q_[1], q_[2], q_[3]}, side_, true, .005);
            if (!spring.valid) {
                fault_latched_ = true;
                *fault_output_ = 102;
                stop_outputs();
                publish();
                return;
            }
            chassis::JointVector effort{};
            for (int i = h; i <= k; ++i) {
                const auto result = response_torque(target_[i], q_[i], dq_[i], spring.applied[i]);
                effort[i] = result.total;
                *pd_out_[i] = result.pd;
                *spring_requested_[i] = spring.requested[i];
                *spring_applied_[i] = spring.applied[i];
                *total_out_[i] = result.total;
                *target_out_[i] = target_[i];
            }
            chassis::JointVector caps{40., 40., 40., 40., 4.5, 4.5};
            caps[h] = *cap_[h];
            caps[k] = *cap_[k];
            const auto constrained = chassis::JointSolver::constrain(effort, q_, caps);
            for (int i = h; i <= k; ++i) {
                *torque_[i] = constrained[i];
                *limited_[i] = std::abs(constrained[i] + effort[i]) > 1e-9;
            }
            *pd_end_ = now_ns();
        }
        publish();
    }

private:
    static std::uint64_t now_ns() {
        return std::chrono::duration_cast<std::chrono::nanoseconds>(
                   std::chrono::steady_clock::now().time_since_epoch())
            .count();
    }
    void new_session() {
        session_config_.capture_seconds = trials_[trial_].duration;
        session_ = std::make_unique<ResponseSession>(session_config_);
    }
    void stop_outputs() {
        *enable_ = false;
        for (auto& output : torque_)
            *output = 0.;
        for (int i = 0; i < 4; ++i) {
            *pd_out_[i] = *spring_requested_[i] = *spring_applied_[i] = *total_out_[i] = 0.;
        }
        compensation_.reset();
    }
    void publish() {
        *phase_ = static_cast<int>(session_->phase());
        *capture_ = session_->capture_active();
        *trial_output_ = static_cast<int>(trial_);
        *validation_ = trials_[trial_].validation;
        *kind_ = trials_[trial_].kind;
        *elapsed_ = session_->elapsed();
        *scheduled_ns_ =
            std::chrono::duration_cast<std::chrono::nanoseconds>(scheduled_->time_since_epoch())
                .count();
    }

    InputInterface<std::size_t> tick_;
    InputInterface<double> rate_;
    InputInterface<std::chrono::steady_clock::time_point> scheduled_;
    InputInterface<rmcs_msgs::Switch> left_, right_;
    InputInterface<bool> remote_, ready_;
    std::array<InputInterface<double>, 6> angle_, velocity_, cap_, measured_torque_;
    std::array<InputInterface<std::uint64_t>, 6> stamp_;
    std::array<InputInterface<std::uint64_t>, 4> sequence_;
    std::array<InputInterface<double>, 4> span_, mos_, rotor_;
    OutputInterface<bool> enable_, wheels_, capture_, validation_;
    OutputInterface<int> selected_, phase_, fault_output_, trial_output_, fixture_, kind_;
    OutputInterface<std::size_t> reset_count_;
    OutputInterface<double> elapsed_, kp_output_, kd_output_, pd_hz_, reference_hz_, gain_output_,
        beta_output_;
    OutputInterface<bool> extrapolated_;
    std::array<OutputInterface<bool>, 4> limited_;
    OutputInterface<std::uint64_t> reference_ns_, pd_start_, pd_end_, scheduled_ns_;
    std::array<OutputInterface<double>, 6> torque_;
    std::array<OutputInterface<double>, 5> auxiliary_;
    std::array<OutputInterface<double>, 4> q_out_, target_out_, pd_out_, spring_requested_,
        spring_applied_, total_out_, dose_;
    ResponseSpringCompensation compensation_;
    ResponseThermalLimits thermal_{};
    std::array<std::unique_ptr<ResponseThermalGuard>, 2> guards_;
    ResponseSessionConfig session_config_{};
    std::unique_ptr<ResponseSession> session_;
    ResponseControlClock clock_;
    std::vector<ResponseTrial> trials_;
    std::array<WheelLegEncoderUnwrap, 4> encoders_;
    std::array<std::uint64_t, 4> last_sequence_{};
    chassis::JointVector q_{}, dq_{}, target_{};
    ResponsePose transition_from_;
    int side_ = 0;
    std::size_t trial_ = 0, start_trial_ = 0, end_trial_ = 0;
    bool approved_ = false, fault_latched_ = false, aligned_ = false, was_down_ = false;
    double timeout_ = 0., move_seconds_ = 0., tolerance_ = 0., cooldown_temperature_ = 0.;
    double origin_ = 0., branch_ = 0.;
    std::uint64_t last_ns_ = 0;
};

} // namespace rmcs_core::controller::identification

PLUGINLIB_EXPORT_CLASS(
    rmcs_core::controller::identification::WheelLegResponseController, rmcs_executor::Component)
