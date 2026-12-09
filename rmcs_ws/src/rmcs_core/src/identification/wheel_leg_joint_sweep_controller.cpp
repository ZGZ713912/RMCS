#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include <eigen3/Eigen/Core>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/logging.hpp>
#include <rclcpp/node.hpp>
#include <rmcs_executor/component.hpp>
#include <rmcs_msgs/switch.hpp>

#include "controller/chassis/wheel_leg/control_data/jump_policy.hpp"
#include "controller/chassis/wheel_leg/control_data/recovery_geometry.hpp"
#include "controller/chassis/wheel_leg/joint_control.hpp"
#include "hardware/util/feedback_freshness.hpp"
#include "waveform_profile.hpp"
#include "wheel_leg_common_turn_plan.hpp"

namespace rmcs_core::controller::identification {

namespace wheel_leg = chassis::wheel_leg;

class WheelLegJointSweepController
    : public rmcs_executor::Component
    , public rclcpp::Node {
    using Clock = std::chrono::steady_clock;
    using JointVector = wheel_leg::JointVector;
    using LegVector = wheel_leg::LegVector;

public:
    explicit WheelLegJointSweepController()
        : Node(
              get_component_name(),
              rclcpp::NodeOptions{}.automatically_declare_parameters_from_overrides(true)) {
        const auto side = get_parameter("side").as_string();
        if (side != "left" && side != "right")
            throw std::invalid_argument("Parameter 'side' must be left or right");
        active_side_ = side == "left" ? 0 : 1;
        const auto [hip, knee] = active_joints();
        const auto joints = get_parameter("joints").as_string_array();
        for (const auto& joint : joints) {
            if (joint != "hip" && joint != "knee")
                throw std::invalid_argument("Parameter 'joints' must contain hip, knee, or both");
            const auto index = joint == "hip" ? hip : knee;
            if (selected_[index])
                throw std::invalid_argument("Parameter 'joints' contains a duplicate joint");
            selected_[index] = true;
        }
        if (joints.empty())
            throw std::invalid_argument("Parameter 'joints' cannot be empty");

        const auto mode = get_parameter("mode").as_string();
        if (mode != "position_pd" && mode != "torque_open_loop" && mode != "common_turn")
            throw std::invalid_argument(
                "Parameter 'mode' must be position_pd, torque_open_loop, or common_turn");
        open_loop_ = mode == "torque_open_loop";
        common_turn_ = mode == "common_turn";
        if (common_turn_ && (!selected_[hip] || !selected_[knee]))
            throw std::invalid_argument("Common turns require both hip and knee");
        if (!common_turn_) {
            waveform_.emplace(*this, "sweep.");
            configure_waveform(joints.size());
        }

        if (has_parameter("relative_delta_bounds_rad")) {
            const auto bounds = read_array<4>("relative_delta_bounds_rad");
            for (std::size_t side_index = 0; side_index < sweep_bounds_.size(); ++side_index) {
                const auto& mechanical = wheel_leg::kMechanicalBounds[side_index];
                const auto lower = bounds[2 * side_index], upper = bounds[2 * side_index + 1];
                if (lower < mechanical[0] || upper > mechanical[1]
                    || upper - lower <= 2.0 * wheel_leg::kHingeMargin)
                    throw std::invalid_argument(
                        "Parameter 'relative_delta_bounds_rad' exceeds a hip-knee limit or has no "
                        "usable travel");
                sweep_bounds_[side_index] = {lower, upper};
            }
        }
        if (common_turn_) {
            const auto& bounds = sweep_bounds_[active_side_];
            const double delta = kCommonTurnDeltaRad[active_side_];
            if (delta <= bounds[0] + wheel_leg::kHingeMargin
                || delta >= bounds[1] - wheel_leg::kHingeMargin)
                throw std::invalid_argument("The 70-degree turn pose exceeds the hip-knee limit");
        } else if (has_parameter("center_angles_rad")) {
            configured_center_ = read_array<4>("center_angles_rad");
            if (!in_sweep_range(*configured_center_))
                throw std::invalid_argument(
                    "Parameter 'center_angles_rad' exceeds a hip-knee limit");
        }

        const double hip_kp =
            read_nonnegative_parameter(*this, "hip_kp", wheel_leg::jump_policy::kLegKp);
        const double hip_kd =
            read_nonnegative_parameter(*this, "hip_kd", wheel_leg::jump_policy::kLegKd);
        const double knee_kp =
            read_nonnegative_parameter(*this, "knee_kp", wheel_leg::jump_policy::kLegKp);
        const double knee_kd =
            read_nonnegative_parameter(*this, "knee_kd", wheel_leg::jump_policy::kLegKd);
        if (hip_kp == 0.0 || knee_kp == 0.0)
            throw std::invalid_argument("Position hold requires positive hip and knee Kp");
        kp_ = {hip_kp, knee_kp, hip_kp, knee_kp};
        kd_ = {hip_kd, knee_kd, hip_kd, knee_kd};
        torque_limit_ = read_positive_parameter("max_torque_nm");
        if (torque_limit_ > wheel_leg::kLegTorqueLimit)
            throw std::invalid_argument("Parameter 'max_torque_nm' exceeds the drive torque limit");
        torque_slew_rate_ = read_nonnegative_parameter(*this, "torque_slew_rate_nm_s", 0.0);
        alignment_torque_slew_rate_ =
            read_nonnegative_parameter(*this, "alignment_torque_slew_rate_nm_s", torque_slew_rate_);
        if (!common_turn_)
            configure_holding_torque();

        travel_limit_ = read_positive_parameter("max_travel_rad");
        speed_limit_ = read_positive_parameter("max_speed_rad_s");
        if (common_turn_
            && (travel_limit_ < WheelLegCommonTurnPlan::kTravelRad
                || speed_limit_ <= WheelLegCommonTurnPlan::kSpeedsRadS.back()))
            throw std::invalid_argument("Motion limits must accommodate the common-turn reference");
        alignment_speed_ = common_turn_ ? 0.0 : read_positive_parameter("alignment_speed_rad_s");
        settle_position_ = read_positive_parameter("settle_position_rad");
        settle_speed_ = read_positive_parameter("settle_speed_rad_s");
        settle_duration_s_ = read_nonnegative_parameter(*this, "settle_duration_s");
        settle_timeout_s_ = read_positive_parameter("settle_timeout_s");
        if (settle_duration_s_ >= settle_timeout_s_)
            throw std::invalid_argument(
                "Parameter 'settle_timeout_s' must exceed 'settle_duration_s'");
        arming_timeout_s_ = read_positive_parameter("arming_timeout_s");
        transition_s_ = common_turn_ ? 0.0 : read_positive_parameter("transition_s");
        if (waveform_ && transition_s_ > waveform_->duration_s() / 2.0)
            throw std::invalid_argument("Parameter 'transition_s' exceeds half the sweep duration");
        const auto feedback_timeout_ms = read_positive_parameter("feedback_timeout_ms");
        if (feedback_timeout_ms > 100.0)
            throw std::invalid_argument("Parameter 'feedback_timeout_ms' must not exceed 100 ms");
        feedback_timeout_ns_ = static_cast<std::uint64_t>(feedback_timeout_ms * 1.e6);

        register_input("/remote/switch/left", switch_left_);
        register_input("/remote/switch/right", switch_right_);
        register_input("/predefined/update_rate", update_rate_);
        register_input("/predefined/timestamp", timestamp_);
        register_input("/wheel_leg/state/position", position_);
        register_input("/wheel_leg/state/velocity", velocity_);
        if (common_turn_) {
            register_input("/wheel_leg/state/gravity", gravity_);
            register_input("/wheel_leg/imu/attitude_steady_ns", attitude_ns_);
            register_output("/wheel_leg/sweep/side", side_output_, static_cast<int>(active_side_));
            register_output("/wheel_leg/sweep/turn_stage", turn_stage_, -1);
            register_output("/wheel_leg/sweep/turn_stage_elapsed_s", turn_stage_elapsed_, 0.0);
            register_output("/wheel_leg/sweep/turn_speed_rad_s", turn_speed_, 0.0);
            register_output("/wheel_leg/sweep/turn_direction", turn_direction_, 0);
        }
        for (std::size_t i = 0; i < selected_.size(); ++i) {
            const auto joint = std::string{wheel_leg::kJointNames[i]};
            const auto prefix = "/wheel_leg/" + joint;
            const auto trace = "/wheel_leg/sweep/" + joint;
            register_input(prefix + "/status", status_[i]);
            register_input(prefix + "/feedback_steady_ns", feedback_ns_[i]);
            register_output(prefix + "/control_torque", control_torque_[i], kNaN);
            register_output(trace + "/selected", selected_output_[i], selected_[i]);
            register_output(trace + "/target_angle", target_angle_[i], kNaN);
            register_output(trace + "/excitation", excitation_[i], 0.0);
            register_output(trace + "/requested_torque", requested_torque_[i], kNaN);
            register_output(trace + "/limited", limited_[i], false);
            register_output(trace + "/torque_slew_limited", torque_slew_limited_[i], false);
            if (common_turn_) {
                register_output(trace + "/target_velocity", target_velocity_[i], kNaN);
                register_output(trace + "/pd_torque_model", pd_torque_[i], kNaN);
                register_output(trace + "/spring_torque_model", spring_torque_[i], kNaN);
                register_output(trace + "/gravity_torque_model", gravity_torque_[i], kNaN);
            }
        }
        register_output("/wheel_leg/sweep/state", state_, static_cast<int>(State::kDisabled));
        register_output("/wheel_leg/sweep/fault", fault_, 0);
        register_output("/wheel_leg/sweep/remote_left", remote_left_, 0);
        register_output("/wheel_leg/sweep/remote_right", remote_right_, 0);
        register_output("/wheel_leg/sweep/run_id", run_id_, std::uint64_t{0});
        register_output("/wheel_leg/sweep/elapsed_s", elapsed_s_, 0.0);
        register_output("/wheel_leg/sweep/frequency_hz", frequency_hz_, 0.0);
        register_output("/wheel_leg/sweep/envelope", envelope_, 0.0);
        register_output("/wheel_leg/sweep/torque_open_loop", open_loop_output_, open_loop_);
    }

    void before_updating() override {
        if (common_turn_ && *update_rate_ != 1000.)
            throw std::invalid_argument("Common turns require a 1 kHz executor");
        stop();
    }

    void update() override {
        using rmcs_msgs::Switch;
        const auto left = *switch_left_, right = *switch_right_;
        *remote_left_ = static_cast<int>(left);
        *remote_right_ = static_cast<int>(right);
        if (left == Switch::UNKNOWN || right == Switch::UNKNOWN) {
            start_pending_ = false;
            if (state() != State::kDisabled && state() != State::kFault
                && !(common_turn_ && state() == State::kComplete))
                fail(Fault::kRemoteInvalid, "remote switch input lost or invalid");
            return;
        }
        if (left == Switch::DOWN && right == Switch::DOWN) {
            if (!start_pending_)
                stop();
            start_pending_ = true;
            return;
        }

        const auto now = *timestamp_;
        if (state() == State::kDisabled) {
            if (left == Switch::UP || right == Switch::UP)
                start_pending_ = false;
            if (start_pending_ && left == Switch::MIDDLE && right == Switch::MIDDLE)
                begin_arming(now);
            return;
        }
        if (state() == State::kFault || (common_turn_ && state() == State::kComplete))
            return;
        if (common_turn_ && (left != Switch::MIDDLE || right != Switch::MIDDLE)) {
            fail(Fault::kRemoteInvalid, "remote has left double-middle");
            return;
        }
        if (state() == State::kArming) {
            update_arming(now);
            if (state() == State::kAligning || state() == State::kSweeping)
                publish_torque();
            return;
        }

        if (common_turn_) {
            const auto host_ns = steady_now_ns();
            if (!drive_feedback_valid(host_ns, false)) {
                fail(Fault::kFeedback, "active joint feedback stale, invalid or drive disabled");
                return;
            }
            if (!attitude_valid(host_ns)) {
                fail(Fault::kImu, "IMU attitude stale or invalid");
                return;
            }
        }
        if (peak_joint_speed() > speed_limit_) {
            fail(Fault::kMotionLimit, "joint speed exceeds the test limit");
            return;
        }
        const auto pose = measured_pose();
        const bool outside_sweep_range = !in_sweep_range(pose);
        const bool realign = !common_turn_ && state() == State::kSweeping && outside_sweep_range;
        if (common_turn_ && outside_sweep_range) {
            fail(Fault::kMotionLimit, "common turn exceeded the angle or travel limit");
            return;
        }
        if (realign) {
            RCLCPP_WARN(get_logger(), "Sweep left its angular range, returning under position PD");
            *elapsed_s_ = *frequency_hz_ = *envelope_ = 0.0;
            begin_positioning(State::kAligning, now, pose);
        } else if (
            run_.sweep_start_pose && (common_turn_ || state() == State::kSweeping)
            && !within_sweep_travel(pose)) {
            fail(Fault::kMotionLimit, "joint travel exceeds the sweep limit");
            return;
        }

        if (realign || now - run_.last_command_at >= kCommandPeriod) {
            run_.last_command_at = now;
            switch (state()) {
            case State::kAligning:
            case State::kReturning: update_positioning(now); break;
            case State::kSweeping: update_sweep(now); break;
            case State::kComplete: update_torque_request(run_.center); break;
            default: break;
            }
        } else if (torque_slew_rate() == 0.0) {
            return;
        }
        if (state() != State::kFault && !(common_turn_ && state() == State::kComplete))
            publish_torque();
    }

private:
    enum class State { kDisabled, kArming, kAligning, kSweeping, kReturning, kComplete, kFault };
    enum class Fault {
        kNone,
        kArmingTimeout,
        kFeedback,
        kMotionLimit,
        kCenter,
        kSettling,
        kCommand,
        kRemoteInvalid,
        kImu
    };

    struct Run {
        Clock::time_point stage_started_at{}, last_command_at{};
        std::optional<Clock::time_point> settled_since;
        std::array<std::uint64_t, 4> arm_feedback_ns{};
        std::optional<LegVector> sweep_start_pose;
        LegVector center{}, move_from{};
        JointVector requested_torque{}, last_torque{}, transition_torque{}, bias{};
        std::array<bool, 4> target_limited{};
        double move_duration_s = 0.0;
    };

    static constexpr auto kCommandPeriod = std::chrono::milliseconds{5};
    static constexpr int kDriveEnabled = 1;
    static constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
    static constexpr std::uint64_t kAttitudeTimeoutNs = 20'000'000;
    // Drive-angle difference at the 70-degree knee pose in the left and right calibrations.
    static constexpr std::array kCommonTurnDeltaRad{0.604665437806714, 0.60470185826905198};

    void configure_waveform(std::size_t joint_count) {
        const auto [hip, knee] = active_joints();
        const auto phase = get_parameter_or<std::string>("pair_phase", "in_phase");
        if (phase != "in_phase" && phase != "anti_phase")
            throw std::invalid_argument("Parameter 'pair_phase' must be in_phase or anti_phase");
        if (phase == "anti_phase" && joint_count == 2)
            phase_offset_[knee] = 0.5;

        const auto position_amplitude = read_array<2>("position_amplitude_rad");
        const auto torque_amplitude = read_array<2>("torque_amplitude_nm");
        for (std::size_t i = 0; i < position_amplitude.size(); ++i) {
            if (position_amplitude[i] < 0.0 || torque_amplitude[i] < 0.0)
                throw std::invalid_argument("Sweep amplitudes must be non-negative");
            if (selected_[hip + i])
                amplitude_[hip + i] = open_loop_ ? torque_amplitude[i] : position_amplitude[i];
        }
        if (has_parameter("torque_bias_nm")) {
            const auto bias = read_array<2>("torque_bias_nm");
            torque_bias_.emplace();
            std::copy(bias.begin(), bias.end(), torque_bias_->begin() + hip);
        }
    }

    void configure_holding_torque() {
        if (has_parameter("holding_torque_scale.delta_rad")
            || has_parameter("holding_torque_scale.factor")) {
            holding_scale_delta_ =
                get_parameter("holding_torque_scale.delta_rad").as_double_array();
            holding_scale_factor_ = get_parameter("holding_torque_scale.factor").as_double_array();
            if (holding_scale_delta_.size() < 2
                || holding_scale_delta_.size() != holding_scale_factor_.size()
                || !std::ranges::all_of(
                    holding_scale_delta_, [](double v) { return std::isfinite(v); })
                || std::adjacent_find(
                       holding_scale_delta_.begin(), holding_scale_delta_.end(),
                       [](double a, double b) { return a >= b; })
                       != holding_scale_delta_.end()
                || !std::ranges::all_of(
                    holding_scale_factor_, [](double v) { return std::isfinite(v) && v >= 0.0; }))
                throw std::invalid_argument(
                    "holding_torque_scale requires increasing finite angles and non-negative "
                    "factors");
        }
        if (has_parameter("holding_torque_nm")) {
            holding_torque_ = read_array<4>("holding_torque_nm");
            const auto max_scale = holding_scale_factor_.empty()
                                     ? 1.0
                                     : *std::ranges::max_element(holding_scale_factor_);
            if (std::ranges::any_of(active_joints(), [this, max_scale](std::size_t i) {
                    return std::abs(holding_torque_[i]) * max_scale >= torque_limit_;
                }))
                throw std::invalid_argument(
                    "Parameter 'holding_torque_nm' must leave torque margin for feedback");
        }
    }

    template <std::size_t N>
    std::array<double, N> read_array(const std::string& name) const {
        const auto values = get_parameter(name).as_double_array();
        if (values.size() != N
            || !std::ranges::all_of(values, [](double x) { return std::isfinite(x); }))
            throw std::invalid_argument(
                "Parameter '" + name + "' must contain " + std::to_string(N) + " finite values");
        std::array<double, N> result;
        std::ranges::copy(values, result.begin());
        return result;
    }

    double read_positive_parameter(const std::string& name) const {
        const auto value = read_nonnegative_parameter(*this, name);
        if (value == 0.0)
            throw std::invalid_argument("Parameter '" + name + "' must be positive");
        return value;
    }

    State state() const { return static_cast<State>(*state_); }

    std::array<std::size_t, 2> active_joints() const {
        const auto hip = 2 * active_side_;
        return {hip, hip + 1};
    }

    LegVector measured_pose() const {
        return {(*position_)[0], (*position_)[1], (*position_)[2], (*position_)[3]};
    }

    double relative_angle(const LegVector& q) const {
        const auto [hip, knee] = active_joints();
        return active_side_ == 0 ? q[knee] - q[hip] : q[hip] - q[knee];
    }

    bool in_sweep_range(const LegVector& q) const {
        const auto relative = relative_angle(q);
        const auto& bounds = sweep_bounds_[active_side_];
        return relative >= bounds[0] && relative <= bounds[1];
    }

    static std::uint64_t steady_now_ns() {
        // Feedback is stamped by the hardware thread, after the executor's scheduled timestamp.
        return static_cast<std::uint64_t>(
            std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now().time_since_epoch())
                .count());
    }

    bool drive_feedback_valid(std::uint64_t now_ns, bool arming) const {
        for (const auto i : active_joints()) {
            const auto stamp = *feedback_ns_[i];
            if (*status_[i] != kDriveEnabled
                || !hardware::feedback_fresh(now_ns, stamp, feedback_timeout_ns_)
                || (arming && stamp <= run_.arm_feedback_ns[i]) || !std::isfinite((*position_)[i])
                || !std::isfinite((*velocity_)[i]))
                return false;
        }
        return true;
    }

    bool attitude_valid(std::uint64_t now_ns) const {
        return hardware::feedback_fresh(now_ns, *attitude_ns_, kAttitudeTimeoutNs)
            && gravity_->allFinite() && std::abs(gravity_->squaredNorm() - 1.) <= 1e-3;
    }

    double peak_joint_speed() const {
        const auto [hip, knee] = active_joints();
        return std::max(std::abs((*velocity_)[hip]), std::abs((*velocity_)[knee]));
    }

    bool within_sweep_travel(const LegVector& q) const {
        for (const auto i : active_joints())
            if (std::abs(q[i] - (*run_.sweep_start_pose)[i]) > travel_limit_)
                return false;
        return true;
    }

    bool settled_at_center() const {
        for (const auto i : active_joints())
            if (std::abs((*position_)[i] - run_.center[i]) > settle_position_
                || std::abs((*velocity_)[i]) > settle_speed_)
                return false;
        return true;
    }

    void stop(Fault fault = Fault::kNone, State phase = State::kDisabled) {
        run_ = {};
        start_pending_ = false;
        *state_ = static_cast<int>(fault == Fault::kNone ? phase : State::kFault);
        *fault_ = static_cast<int>(fault);
        *elapsed_s_ = *frequency_hz_ = *envelope_ = 0.0;
        if (common_turn_)
            clear_turn_stage();
        for (std::size_t i = 0; i < selected_.size(); ++i) {
            *control_torque_[i] = *requested_torque_[i] = *target_angle_[i] = kNaN;
            *excitation_[i] = 0.0;
            *limited_[i] = *torque_slew_limited_[i] = false;
            if (common_turn_)
                *target_velocity_[i] = *pd_torque_[i] = *spring_torque_[i] = *gravity_torque_[i] =
                    kNaN;
        }
    }

    void fail(Fault fault, const char* reason) {
        RCLCPP_WARN(get_logger(), "Wheel-leg sweep stopped: %s", reason);
        stop(fault);
    }

    void clear_turn_stage() {
        *turn_stage_ = -1;
        *turn_speed_ = *turn_stage_elapsed_ = 0.0;
        *turn_direction_ = 0;
    }

    void begin_arming(Clock::time_point now) {
        start_pending_ = false;
        ++*run_id_;
        if (common_turn_ && !attitude_valid(steady_now_ns())) {
            fail(Fault::kImu, "valid IMU attitude required before arming");
            return;
        }
        *state_ = static_cast<int>(State::kArming);
        run_.stage_started_at = now;
        for (const auto i : active_joints()) {
            run_.arm_feedback_ns[i] = *feedback_ns_[i];
            *control_torque_[i] = *requested_torque_[i] = 0.0;
        }
    }

    void update_arming(Clock::time_point now) {
        const auto host_ns = steady_now_ns();
        if (common_turn_ && !attitude_valid(host_ns)) {
            fail(Fault::kImu, "IMU attitude stale or invalid during arming");
            return;
        }
        if (std::chrono::duration<double>(now - run_.stage_started_at).count()
            >= arming_timeout_s_) {
            fail(Fault::kArmingTimeout, "no fresh enabled feedback from the test leg drives");
            return;
        }
        if (!drive_feedback_valid(host_ns, true))
            return;

        if (peak_joint_speed() > speed_limit_) {
            fail(Fault::kMotionLimit, "initial joint speed exceeds the test limit");
            return;
        }

        const auto pose = measured_pose();
        if (common_turn_) {
            if (!in_sweep_range(pose)) {
                fail(Fault::kMotionLimit, "initial hip-knee angle exceeds the common-turn limit");
                return;
            }
            const auto [hip, knee] = active_joints();
            run_.center = pose;
            run_.center[knee] =
                pose[hip] + (active_side_ == 0 ? 1. : -1.) * kCommonTurnDeltaRad[active_side_];
        } else {
            auto center_bounds = sweep_bounds_;
            if (!configured_center_ && !in_sweep_range(pose)) {
                auto& bounds = center_bounds[active_side_];
                // An inferred center needs room for settling with residual position error.
                const auto margin = std::min(
                    2.0 * settle_position_ + wheel_leg::kHingeMargin,
                    (bounds[1] - bounds[0]) * .25);
                bounds = {bounds[0] + margin, bounds[1] - margin};
            }
            run_.center =
                wheel_leg::paired_targets(configured_center_.value_or(pose), pose, center_bounds);
        }
        begin_positioning(State::kAligning, now, pose);
        run_.last_command_at = now;
        update_positioning(now);
    }

    void begin_positioning(State phase, Clock::time_point now, const LegVector& from) {
        *state_ = static_cast<int>(phase);
        run_.stage_started_at = now;
        run_.settled_since.reset();
        run_.move_from = from;
        run_.move_duration_s = 0.0;
        if (common_turn_) {
            if (phase == State::kAligning)
                run_.move_duration_s = WheelLegCommonTurnPlan::kPreparationSeconds;
            return;
        }
        for (const auto i : active_joints())
            run_.move_duration_s = std::max(
                run_.move_duration_s, std::abs(run_.center[i] - from[i]) / alignment_speed_);
    }

    void update_positioning(Clock::time_point now) {
        const bool returning = state() == State::kReturning;
        const auto elapsed_s = std::chrono::duration<double>(now - run_.stage_started_at).count();
        const auto ready_at =
            returning ? std::max(run_.move_duration_s, transition_s_) : run_.move_duration_s;
        if (elapsed_s >= ready_at + settle_timeout_s_) {
            fail(Fault::kSettling, "test pose did not settle");
            return;
        }

        auto desired = run_.center;
        if (common_turn_) {
            const auto preparation = WheelLegCommonTurnPlan::preparation(elapsed_s);
            for (const auto i : active_joints()) {
                if (!returning)
                    desired[i] = std::lerp(run_.move_from[i], run_.center[i], preparation.fraction);
                *target_velocity_[i] =
                    returning ? 0. : (run_.center[i] - run_.move_from[i]) * preparation.rate_s;
            }
        } else if (elapsed_s < run_.move_duration_s) {
            for (const auto i : active_joints())
                desired[i] =
                    std::lerp(run_.move_from[i], run_.center[i], elapsed_s / run_.move_duration_s);
        }
        const auto blend =
            returning && !common_turn_ ? smooth_ramp(elapsed_s / transition_s_) : 1.0;
        if (!update_torque_request(desired, {}, false, blend))
            return;

        if (elapsed_s < ready_at || !settled_at_center()
            || (!returning && !in_sweep_range(measured_pose()))) {
            run_.settled_since.reset();
            return;
        }
        if (!run_.settled_since)
            run_.settled_since = now;
        if (std::chrono::duration<double>(now - *run_.settled_since).count() < settle_duration_s_)
            return;
        if (returning) {
            if (common_turn_) {
                stop(Fault::kNone, State::kComplete);
                *elapsed_s_ = WheelLegCommonTurnPlan::rotation_duration_s();
            } else {
                *state_ = static_cast<int>(State::kComplete);
            }
            return;
        }

        begin_sweep(now);
    }

    void begin_sweep(Clock::time_point now) {
        const auto pose = measured_pose();
        if (!common_turn_) {
            for (const auto i : active_joints()) {
                const auto reach = open_loop_ ? 0.0 : amplitude_[i] * waveform_->peak_amplitude();
                const auto center_error = std::abs(run_.center[i] - pose[i]);
                if (!(center_error + reach <= travel_limit_)) {
                    RCLCPP_WARN(
                        get_logger(),
                        "Sweep start pose: %s is %.3f rad from the center, plus %.3f rad of "
                        "excitation (travel limit %.3f rad)",
                        wheel_leg::kJointNames[i], center_error, reach, travel_limit_);
                    fail(
                        Fault::kCenter,
                        "position error and sweep amplitude exceed the travel limit");
                    return;
                }
            }
        }
        if (run_.sweep_start_pose)
            ++*run_id_;
        run_.sweep_start_pose = common_turn_ ? run_.center : pose;
        run_.transition_torque = run_.last_torque;
        run_.bias = run_.last_torque;
        if (open_loop_ && torque_bias_)
            for (const auto i : active_joints())
                if (selected_[i])
                    run_.bias[i] = (*torque_bias_)[i];
        *state_ = static_cast<int>(State::kSweeping);
        run_.stage_started_at = now;
        update_sweep(now);
    }

    static double smooth_ramp(double progress) {
        const auto x = std::clamp(progress, 0.0, 1.0);
        return x * x * (3.0 - 2.0 * x);
    }

    void update_sweep(Clock::time_point now) {
        const auto elapsed = now - run_.stage_started_at;
        const auto elapsed_s = std::chrono::duration<double>(elapsed).count();
        const auto duration_s =
            common_turn_ ? WheelLegCommonTurnPlan::rotation_duration_s() : waveform_->duration_s();
        if (elapsed_s >= duration_s) {
            *elapsed_s_ = duration_s;
            *frequency_hz_ = *envelope_ = 0.0;
            if (common_turn_)
                clear_turn_stage();
            run_.transition_torque = run_.last_torque;
            auto from = run_.center;
            if (open_loop_)
                for (const auto i : active_joints())
                    if (selected_[i])
                        from[i] = (*position_)[i];
            begin_positioning(State::kReturning, now, from);
            update_positioning(now);
            return;
        }

        *elapsed_s_ = elapsed_s;
        if (common_turn_) {
            update_common_turn(elapsed_s);
            return;
        }
        const auto entry = smooth_ramp(elapsed_s / transition_s_);
        const auto envelope =
            std::min(entry, smooth_ramp((duration_s - elapsed_s) / transition_s_));
        *frequency_hz_ = waveform_->frequency_hz(elapsed);
        *envelope_ = envelope;
        auto desired = run_.center;
        LegVector excitation{};
        for (const auto i : active_joints()) {
            if (!selected_[i])
                continue;
            excitation[i] = envelope * amplitude_[i] * waveform_->sample(elapsed, phase_offset_[i]);
            if (!open_loop_)
                desired[i] += excitation[i];
        }
        update_torque_request(desired, excitation, open_loop_, entry);
    }

    void update_common_turn(double elapsed_s) {
        const auto sample = WheelLegCommonTurnPlan::sample(elapsed_s);
        const double sign = active_side_ == 0 ? -1. : 1.;
        auto desired = run_.center;
        LegVector excitation{};
        *turn_stage_ = sample.stage;
        *turn_stage_elapsed_ = sample.stage_elapsed_s;
        *turn_speed_ = sample.speed_rad_s;
        *turn_direction_ = sample.direction;
        for (const auto i : active_joints()) {
            excitation[i] = sign * sample.angle_rad;
            desired[i] += excitation[i];
            *target_velocity_[i] = sign * sample.velocity_rad_s;
        }
        update_torque_request(desired, excitation);
    }

    bool update_torque_request(
        const LegVector& desired, const LegVector& excitation = {}, bool open_loop = false,
        double blend = 1.0) {
        const auto pose = measured_pose();
        const auto target =
            common_turn_ ? desired : wheel_leg::paired_targets(desired, pose, command_bounds());
        const auto holding_scale = holding_torque_scale(relative_angle(pose));
        LegVector spring{}, gravity{};
        if (common_turn_) {
            spring = wheel_leg::recovery_v202::compensation(pose);
            gravity = wheel_leg::recovery_v202::support_compensation(
                pose, {gravity_->x(), gravity_->y(), gravity_->z()});
        }
        JointVector torque{};
        for (const auto i : active_joints()) {
            if (open_loop && selected_[i]) {
                torque[i] =
                    std::lerp(run_.transition_torque[i], run_.bias[i], blend) + excitation[i];
            } else if (common_turn_) {
                *pd_torque_[i] = kp_[i] * (target[i] - pose[i]) - kd_[i] * (*velocity_)[i];
                *spring_torque_[i] = spring[i];
                *gravity_torque_[i] = gravity[i];
                torque[i] = *pd_torque_[i] + spring[i] + gravity[i];
            } else {
                torque[i] = holding_torque_[i] * holding_scale + kp_[i] * (target[i] - pose[i])
                          - kd_[i] * (*velocity_)[i];
                if (state() == State::kReturning)
                    torque[i] = std::lerp(run_.transition_torque[i], torque[i], blend);
            }
            if (!std::isfinite(torque[i])) {
                fail(Fault::kCommand, "non-finite requested torque");
                return false;
            }
        }

        run_.requested_torque = torque;
        for (const auto i : active_joints()) {
            const bool torque_controlled = open_loop && selected_[i];
            *target_angle_[i] = torque_controlled ? kNaN : target[i];
            *excitation_[i] = excitation[i];
            run_.target_limited[i] = !torque_controlled && std::abs(target[i] - desired[i]) > 1.e-9;
        }
        return true;
    }

    double holding_torque_scale(double delta) const {
        if (holding_scale_delta_.empty())
            return 1.0;
        const auto upper =
            std::lower_bound(holding_scale_delta_.begin(), holding_scale_delta_.end(), delta);
        if (upper == holding_scale_delta_.begin())
            return holding_scale_factor_.front();
        if (upper == holding_scale_delta_.end())
            return holding_scale_factor_.back();
        const auto i = static_cast<std::size_t>(upper - holding_scale_delta_.begin());
        const auto fraction = (delta - holding_scale_delta_[i - 1])
                            / (holding_scale_delta_[i] - holding_scale_delta_[i - 1]);
        return std::lerp(holding_scale_factor_[i - 1], holding_scale_factor_[i], fraction);
    }

    const wheel_leg::LegBounds& command_bounds() const {
        return common_turn_ || state() == State::kSweeping ? sweep_bounds_
                                                           : wheel_leg::kMechanicalBounds;
    }

    double torque_slew_rate() const {
        return state() == State::kAligning && !run_.sweep_start_pose ? alignment_torque_slew_rate_
                                                                     : torque_slew_rate_;
    }

    void publish_torque() {
        auto torque = run_.requested_torque;
        const auto rate = torque_slew_rate();
        // Use one executor tick even after skipped ticks to bound each transmitted step.
        const auto max_step = rate / *update_rate_;
        for (const auto i : active_joints()) {
            const auto bounded = std::clamp(torque[i], -torque_limit_, torque_limit_);
            *limited_[i] = bounded != torque[i] || run_.target_limited[i];
            torque[i] = rate == 0.0 ? bounded
                                    : std::clamp(
                                          bounded, run_.last_torque[i] - max_step,
                                          run_.last_torque[i] + max_step);
            *torque_slew_limited_[i] = torque[i] != bounded;
        }

        const auto command = wheel_leg::limit_torque(torque, *position_, command_bounds());
        run_.last_torque = wheel_leg::motor_torque(command);
        const auto requested = wheel_leg::motor_torque(run_.requested_torque);
        for (const auto i : active_joints()) {
            *control_torque_[i] = command[i];
            *requested_torque_[i] = requested[i];
            *limited_[i] = *limited_[i] || run_.last_torque[i] != torque[i];
        }
    }

    InputInterface<rmcs_msgs::Switch> switch_left_, switch_right_;
    InputInterface<double> update_rate_;
    InputInterface<Clock::time_point> timestamp_;
    InputInterface<JointVector> position_, velocity_;
    InputInterface<Eigen::Vector3d> gravity_;
    InputInterface<std::uint64_t> attitude_ns_;
    std::array<InputInterface<int>, 4> status_;
    std::array<InputInterface<std::uint64_t>, 4> feedback_ns_;

    std::array<OutputInterface<double>, 4> control_torque_, requested_torque_, target_angle_,
        excitation_;
    std::array<OutputInterface<double>, 4> target_velocity_, pd_torque_, spring_torque_,
        gravity_torque_;
    std::array<OutputInterface<bool>, 4> selected_output_, limited_, torque_slew_limited_;
    OutputInterface<int> state_, fault_, remote_left_, remote_right_;
    OutputInterface<std::uint64_t> run_id_;
    OutputInterface<double> elapsed_s_, frequency_hz_, envelope_;
    OutputInterface<bool> open_loop_output_;
    OutputInterface<int> side_output_, turn_stage_, turn_direction_;
    OutputInterface<double> turn_stage_elapsed_, turn_speed_;

    std::optional<WaveformProfile> waveform_;
    std::size_t active_side_;
    std::array<bool, 4> selected_{};
    LegVector amplitude_{}, phase_offset_{}, holding_torque_{};
    std::vector<double> holding_scale_delta_, holding_scale_factor_;
    wheel_leg::LegBounds sweep_bounds_ = wheel_leg::kRunningTorqueBounds;
    std::optional<LegVector> configured_center_, torque_bias_;
    LegVector kp_, kd_;
    double torque_limit_, torque_slew_rate_, alignment_torque_slew_rate_;
    double travel_limit_, speed_limit_, alignment_speed_;
    double settle_position_, settle_speed_, settle_duration_s_, settle_timeout_s_;
    double arming_timeout_s_, transition_s_;
    std::uint64_t feedback_timeout_ns_;
    bool open_loop_, common_turn_, start_pending_ = false;
    Run run_;
};

} // namespace rmcs_core::controller::identification

PLUGINLIB_EXPORT_CLASS(
    rmcs_core::controller::identification::WheelLegJointSweepController, rmcs_executor::Component)
