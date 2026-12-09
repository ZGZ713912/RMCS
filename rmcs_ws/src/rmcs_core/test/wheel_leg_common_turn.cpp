#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <filesystem>
#include <fstream>
#include <functional>
#include <memory>
#include <numbers>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <eigen3/Eigen/Geometry>
#include <gtest/gtest.h>
#include <pluginlib/class_loader.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rmcs_msgs/switch.hpp>

#include "controller/chassis/wheel_leg/joint_coordinates.hpp"
#include "executor.hpp"
#include "hardware/device/dm_motor.hpp"
#include "identification/wheel_leg_common_turn_plan.hpp"

namespace {

namespace wheel_leg = rmcs_core::controller::chassis::wheel_leg;
using rmcs_core::controller::identification::WheelLegCommonTurnPlan;
using rmcs_core::hardware::device::DmMotor;
using rmcs_executor::Component;
using rmcs_msgs::Switch;
using Clock = std::chrono::steady_clock;
using wheel_leg::LegVector;

constexpr double kPi = std::numbers::pi;
constexpr std::array kDelta{0.604665437806714, 0.60470185826905198};
constexpr int kDisabled = 0, kArming = 1, kAligning = 2, kSweeping = 3, kComplete = 5, kFault = 6;

std::uint64_t now_ns() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now().time_since_epoch())
        .count();
}

class SweepFeedback : public Component {
public:
    explicit SweepFeedback(int side)
        : command_(create_partner_component<CommandSink>("wheel_leg_command_fixture"))
        , motors_{{
              {*this, *command_, "/wheel_leg/left_hip_joint"},
              {*this, *command_, "/wheel_leg/left_knee_joint"},
              {*this, *command_, "/wheel_leg/right_hip_joint"},
              {*this, *command_, "/wheel_leg/right_knee_joint"},
          }}
        , side_(side) {
        register_output("/remote/switch/left", left_output_, Switch::MIDDLE);
        register_output("/remote/switch/right", right_output_, Switch::MIDDLE);
        register_output("/wheel_leg/imu/quaternion", quaternion_, Eigen::Quaterniond::Identity());
        register_output("/wheel_leg/imu/attitude_steady_ns", attitude_ns_, std::uint64_t{0});
        for (std::size_t i = 0; i < motors_.size(); ++i) {
            const auto prefix = std::string{"/wheel_leg/"} + wheel_leg::kJointNames[i];
            register_output(prefix + "/feedback_steady_ns", feedback_ns_[i], std::uint64_t{0});
            motors_[i].configure(
                DmMotor::Config{DmMotor::Type::kDM8009, 1, 1}
                    .set_reversed()
                    .enable_multi_turn_angle());
        }
        for (std::size_t i = 0; i < wheel_angle_.size(); ++i) {
            const auto prefix = std::string{"/wheel_leg/"} + wheel_leg::kJointNames[i + 4];
            register_output(prefix + "/angle", wheel_angle_[i], 0.);
            register_output(prefix + "/velocity", wheel_velocity_[i], 0.);
        }
        register_output("/chassis/voltage", volts_[0], 24.);
        register_output("/chassis/supercap/voltage", volts_[1], 24.);
        register_output("/chassis/buffercap/voltage", volts_[2], 24.);
        command_->motors = &motors_;
    }

    void update() override {
        *left_output_ = left;
        *right_output_ = right;
        const auto received_ns = now_ns();
        *attitude_ns_ = stale_attitude ? received_ns - 100'000'000 : received_ns;
        for (std::size_t i = 0; i < motors_.size(); ++i) {
            if (static_cast<int>(i / 2) != side_)
                continue;
            const double raw = std::remainder(position[i] - wheel_leg::kMotorOffsets[i], 2. * kPi);
            const auto q = encode(raw, kPi, 16);
            const auto dq = encode(velocity[i], 45., 12);
            const auto tau = encode(0., 54., 12);
            const int status = disabled_drive && i % 2 == 1 ? 0 : 1;
            const std::array frame{
                std::byte((status << 4) | 1),
                std::byte(q >> 8),
                std::byte(q & 255),
                std::byte(dq >> 4),
                std::byte(((dq & 15) << 4) | (tau >> 8)),
                std::byte(tau & 255),
                std::byte{25},
                std::byte{25}};
            motors_[i].store_status(frame, stale_joint ? received_ns - 100'000'000 : received_ns);
            motors_[i].update_status();
            *feedback_ns_[i] = motors_[i].feedback_steady_ns();
        }
    }

    const DmMotor& motor(std::size_t axis) const { return motors_[axis]; }
    bool commanded_disabled(std::size_t axis) const { return command_->disabled[axis]; }

    Switch left = Switch::MIDDLE, right = Switch::MIDDLE;
    LegVector position{}, velocity{};
    bool stale_attitude = false, stale_joint = false, disabled_drive = false;

private:
    class CommandSink : public Component {
    public:
        void update() override {
            for (std::size_t i = 0; i < motors->size(); ++i) {
                auto packet = (*motors)[i].generate_command();
                const auto bytes = packet.as_bytes();
                disabled[i] = std::to_integer<unsigned>(bytes[0]) == 0xff
                           && std::to_integer<unsigned>(bytes.back()) == 0xfd;
            }
            *finished_ = true;
        }

        CommandSink() { register_output("/test/command_updated", finished_, false); }
        std::array<DmMotor, 4>* motors = nullptr;
        std::array<bool, 4> disabled{};

    private:
        OutputInterface<bool> finished_;
    };

    static unsigned encode(double value, double bound, int bits) {
        return static_cast<unsigned>(
            std::lround((value + bound) / (2. * bound) * ((1 << bits) - 1)));
    }

    OutputInterface<Switch> left_output_, right_output_;
    OutputInterface<Eigen::Quaterniond> quaternion_;
    OutputInterface<std::uint64_t> attitude_ns_;
    std::array<OutputInterface<std::uint64_t>, 4> feedback_ns_;
    std::array<OutputInterface<double>, 2> wheel_angle_, wheel_velocity_;
    std::array<OutputInterface<double>, 3> volts_;
    std::shared_ptr<CommandSink> command_;
    std::array<DmMotor, 4> motors_;
    int side_;
};

class SweepTrace : public Component {
public:
    explicit SweepTrace(bool common_turn) {
        register_input("/wheel_leg/state/position", position);
        register_input("/wheel_leg/state/velocity", velocity);
        register_input("/wheel_leg/sweep/run_id", run_id);
        register_input("/wheel_leg/sweep/state", state);
        register_input("/wheel_leg/sweep/fault", fault);
        register_input("/wheel_leg/sweep/elapsed_s", elapsed);
        register_input("/wheel_leg/sweep/torque_open_loop", open_loop);
        if (common_turn) {
            register_input("/wheel_leg/sweep/side", side);
            register_input("/wheel_leg/sweep/turn_stage", stage);
            register_input("/wheel_leg/sweep/turn_direction", direction);
            register_input("/wheel_leg/sweep/turn_speed_rad_s", speed);
        }
        for (std::size_t i = 0; i < target.size(); ++i) {
            const auto prefix = std::string{"/wheel_leg/sweep/"} + wheel_leg::kJointNames[i];
            register_input(prefix + "/target_angle", target[i]);
            register_input(prefix + "/requested_torque", request[i]);
            if (common_turn) {
                register_input(prefix + "/target_velocity", target_velocity[i]);
                register_input(prefix + "/pd_torque_model", pd[i]);
                register_input(prefix + "/spring_torque_model", spring[i]);
                register_input(prefix + "/gravity_torque_model", gravity[i]);
            }
        }
    }

    void update() override {}

    InputInterface<wheel_leg::JointVector> position, velocity;
    InputInterface<std::uint64_t> run_id;
    InputInterface<int> state, fault, side, stage, direction;
    InputInterface<double> elapsed, speed;
    InputInterface<bool> open_loop;
    std::array<InputInterface<double>, 4> target, request, target_velocity, pd, spring, gravity;
};

struct StopExecutor {};

class SweepDriver : public Component {
public:
    explicit SweepDriver(std::function<void()> step)
        : step_(std::move(step)) {
        register_input("/test/command_updated", command_updated_);
    }

    void update() override {
        try {
            step_();
        } catch (const StopExecutor&) {
            rclcpp::shutdown();
        } catch (...) {
            error = std::current_exception();
            rclcpp::shutdown();
        }
    }

    std::exception_ptr error;

private:
    InputInterface<bool> command_updated_;
    std::function<void()> step_;
};

class CsvOutput {
public:
    CsvOutput()
        : path(
              std::filesystem::temp_directory_path()
              / ("rmcs_turn_sweep_test_" + std::to_string(now_ns()) + ".csv")) {}
    ~CsvOutput() { std::filesystem::remove(path); }

    const std::filesystem::path path;
};

void check_csv(const std::filesystem::path& path, bool common_turn) {
    std::ifstream stream{path};
    std::string header, line;
    ASSERT_TRUE(std::getline(stream, header));
    const auto columns = std::ranges::count(header, ',') + 1;
    EXPECT_EQ(columns, common_turn ? 88 : 75);
    EXPECT_NE(header.find("/wheel_leg/state/position[3]"), std::string::npos);
    if (common_turn) {
        EXPECT_NE(header.find("/wheel_leg/imu/attitude_steady_ns"), std::string::npos);
        EXPECT_NE(header.find("/wheel_leg/sweep/turn_stage_elapsed_s"), std::string::npos);
        EXPECT_NE(
            header.find("/wheel_leg/sweep/right_knee_joint/gravity_torque_model"),
            std::string::npos);
    }
    int rows = 0;
    while (std::getline(stream, line)) {
        ASSERT_EQ(std::ranges::count(line, ',') + 1, columns) << "Data row " << rows;
        ++rows;
    }
    EXPECT_GT(rows, 0);
}

void run_sweep(
    int side, const std::string& mode,
    const std::function<void(const SweepTrace&, SweepFeedback&, std::size_t)>& step) {
    const bool common_turn = mode == "common_turn";
    const CsvOutput csv;
    const std::string base = std::string{RMCS_SWEEP_CONFIG_DIR} + "/wheel-leg-"
                           + (common_turn ? "joints-turn-sweep.yaml" : "joint-sweep.yaml");
    const std::vector<std::string> args{
        "wheel_leg_common_turn",
        "--ros-args",
        "--params-file",
        base,
        "-p",
        side == 0 ? "wheel_leg_joint_sweep:side:=left" : "wheel_leg_joint_sweep:side:=right",
        "-p",
        "wheel_leg_joint_sweep:mode:=" + mode,
        "-p",
        "value_collector:csv_path:=" + csv.path.string(),
        "-p",
        "rmcs_executor:clock:=stepped"};
    std::vector<const char*> argv;
    for (const auto& arg : args)
        argv.push_back(arg.c_str());
    rclcpp::init(static_cast<int>(argv.size()), argv.data());
    {
        pluginlib::ClassLoader<Component> loader{"rmcs_executor", "rmcs_executor::Component"};
        Component::initializing_component_name = "wheel_leg_feedback_fixture";
        auto feedback = std::make_shared<SweepFeedback>(side);
        Component::initializing_component_name = "wheel_leg_state_estimator";
        auto estimator =
            loader.createSharedInstance("rmcs_core::controller::chassis::WheelLegStateEstimator");
        Component::initializing_component_name = "wheel_leg_joint_sweep";
        auto controller = loader.createSharedInstance(
            "rmcs_core::controller::identification::WheelLegJointSweepController");
        Component::initializing_component_name = "value_collector";
        auto collector = loader.createSharedInstance("rmcs_core::debug::ValueCollector");
        Component::initializing_component_name = "wheel_leg_trace";
        auto trace = std::make_shared<SweepTrace>(common_turn);
        Component::initializing_component_name = "wheel_leg_test_driver";
        auto driver = std::make_shared<SweepDriver>([&, tick = std::size_t{0}]() mutable {
            step(*trace, *feedback, tick++);
            if (tick > 220'000)
                throw std::runtime_error("sweep test exceeded the stepped clock horizon");
        });
        rclcpp::executors::SingleThreadedExecutor ros_executor;
        {
            rmcs_executor::Executor executor{"rmcs_executor", ros_executor};
            executor.add_component(feedback);
            executor.add_component(estimator);
            executor.add_component(controller);
            executor.add_component(collector);
            executor.add_component(trace);
            executor.add_component(driver);
            executor.start();
        }
        if (driver->error)
            std::rethrow_exception(driver->error);
    }
    rclcpp::shutdown();
    check_csv(csv.path, common_turn);
}

void follow_target(const SweepTrace& trace, SweepFeedback& feedback, std::size_t axis) {
    if (std::isfinite(*trace.target[axis]))
        feedback.position[axis] = *trace.target[axis];
    if (trace.target_velocity[axis].ready() && std::isfinite(*trace.target_velocity[axis]))
        feedback.velocity[axis] = *trace.target_velocity[axis];
}

TEST(WheelLegCommonTurn, MatchesLegacySpeedRampsAndHolds) {
    const auto first = WheelLegCommonTurnPlan::preparation(0.);
    const auto midpoint = WheelLegCommonTurnPlan::preparation(2.5);
    const auto end = WheelLegCommonTurnPlan::preparation(5.);
    EXPECT_DOUBLE_EQ(first.fraction, 0.);
    EXPECT_DOUBLE_EQ(first.rate_s, 0.);
    EXPECT_DOUBLE_EQ(midpoint.fraction, .5);
    EXPECT_DOUBLE_EQ(midpoint.rate_s, .375);
    EXPECT_DOUBLE_EQ(end.fraction, 1.);
    EXPECT_DOUBLE_EQ(end.rate_s, 0.);

    double start = 0.;
    for (const auto speed : {.2, .6, 1.5, kPi}) {
        const double one_way = 4. * kPi / speed + 1.;
        for (const double offset : {0.25, 0.5, 1., one_way / 2., one_way - .5}) {
            const auto forward = WheelLegCommonTurnPlan::sample(start + offset);
            const auto reverse = WheelLegCommonTurnPlan::sample(start + one_way + offset);
            EXPECT_EQ(forward.direction, 1);
            EXPECT_EQ(reverse.direction, -1);
            EXPECT_NEAR(forward.angle_rad + reverse.angle_rad, 4. * kPi, 1e-12);
            EXPECT_NEAR(forward.velocity_rad_s + reverse.velocity_rad_s, 0., 1e-12);
        }
        const auto early = WheelLegCommonTurnPlan::sample(start + .25);
        EXPECT_NEAR(early.angle_rad, speed * (.25 - std::sin(kPi / 4.) / kPi) / 2., 1e-12);
        EXPECT_NEAR(early.velocity_rad_s, speed * (1. - std::cos(kPi / 4.)) / 2., 1e-12);
        EXPECT_NEAR(
            WheelLegCommonTurnPlan::sample(start + one_way / 2.).velocity_rad_s, speed, 1e-12);
        EXPECT_NEAR(WheelLegCommonTurnPlan::sample(start + one_way).angle_rad, 4. * kPi, 1e-12);
        const auto hold = WheelLegCommonTurnPlan::sample(start + 2. * one_way + 1.);
        EXPECT_EQ(hold.direction, 0);
        EXPECT_DOUBLE_EQ(hold.angle_rad, 0.);
        EXPECT_DOUBLE_EQ(hold.velocity_rad_s, 0.);
        start += 2. * one_way + 2.;
    }
    EXPECT_NEAR(start + 5., 213.3067690106012, 1e-10);
    EXPECT_DOUBLE_EQ(start, WheelLegCommonTurnPlan::rotation_duration_s());
    EXPECT_DOUBLE_EQ(WheelLegCommonTurnPlan::sample(start).angle_rad, 0.);
}

TEST(WheelLegCommonTurn, BothSidesTrackContinuousReferencesAndDisableAtCompletion) {
    for (int side : {0, 1}) {
        SCOPED_TRACE(side);
        const std::size_t hip = 2 * side, knee = hip + 1;
        const double sign = side == 0 ? -1. : 1.;
        const double q0 = wheel_leg::kMotorOffsets[hip] + sign * (kPi - .08);
        double peak_travel = 0.;
        std::size_t aligned_at = 0, swept_at = 0, complete_at = 0, last_reference_at = 0;
        double previous_elapsed = -1., last_command = 0.;
        int stage_mask = 0;
        bool saw_varying_gravity = false, checked_large_error = false;
        double gravity_min = 1.e9, gravity_max = -1.e9;
        run_sweep(side, "common_turn", [&](const auto& trace, auto& feedback, std::size_t tick) {
            ASSERT_EQ(*trace.side, side);
            EXPECT_TRUE(std::isnan(feedback.motor(2 * (1 - side)).control_torque()));
            EXPECT_TRUE(std::isnan(feedback.motor(2 * (1 - side) + 1).control_torque()));
            EXPECT_TRUE(feedback.commanded_disabled(2 * (1 - side)));
            EXPECT_TRUE(feedback.commanded_disabled(2 * (1 - side) + 1));
            EXPECT_EQ(*trace.fault, 0);
            if (tick == 0) {
                EXPECT_EQ(*trace.state, kDisabled);
                feedback.position[hip] = q0;
                feedback.position[knee] = q0 - sign * .3;
                feedback.left = feedback.right = Switch::DOWN;
            } else if (tick == 1) {
                EXPECT_EQ(*trace.state, kDisabled);
                feedback.left = Switch::MIDDLE;
            } else if (tick == 2) {
                EXPECT_EQ(*trace.state, kDisabled);
                feedback.right = Switch::MIDDLE;
            } else if (tick == 3) {
                EXPECT_EQ(*trace.state, kArming);
                EXPECT_DOUBLE_EQ(feedback.motor(hip).control_torque(), 0.);
            }

            if (*trace.state == kAligning) {
                if (!aligned_at)
                    aligned_at = tick;
                EXPECT_NEAR(*trace.target[hip], q0, 1e-4);
                const double delta = -sign * (*trace.target[knee] - *trace.target[hip]);
                const double elapsed = (tick - aligned_at) * .001;
                const auto blend = WheelLegCommonTurnPlan::preparation(elapsed);
                EXPECT_NEAR(delta, std::lerp(.3, kDelta[side], blend.fraction), .001);
            }
            if (*trace.state == kSweeping) {
                if (!swept_at) {
                    swept_at = tick;
                    EXPECT_GE(swept_at - aligned_at, 5300u);
                }
                const auto sample = WheelLegCommonTurnPlan::sample(*trace.elapsed);
                if (previous_elapsed != *trace.elapsed) {
                    if (last_reference_at) {
                        EXPECT_EQ(tick - last_reference_at, 5u);
                    }
                    previous_elapsed = *trace.elapsed;
                    last_reference_at = tick;
                    for (const auto i : {hip, knee}) {
                        const double kp = i == hip ? 135. : 125.;
                        const double kd = i == hip ? 4.8 : 4.;
                        EXPECT_NEAR(
                            *trace.pd[i],
                            kp * (*trace.target[i] - (*trace.position)[i])
                                - kd * (*trace.velocity)[i],
                            1e-10);
                        EXPECT_NEAR(
                            -*trace.request[i], *trace.pd[i] + *trace.spring[i] + *trace.gravity[i],
                            1e-10);
                    }
                    gravity_min = std::min(gravity_min, *trace.gravity[hip]);
                    gravity_max = std::max(gravity_max, *trace.gravity[hip]);
                    saw_varying_gravity |= gravity_max - gravity_min > .1;
                }
                EXPECT_EQ(*trace.stage, sample.stage);
                EXPECT_EQ(*trace.direction, sample.direction);
                EXPECT_DOUBLE_EQ(*trace.speed, sample.speed_rad_s);
                ASSERT_GE(sample.stage, 0);
                stage_mask |= 1 << sample.stage;
                peak_travel = std::max(peak_travel, sign * (*trace.target[hip] - q0));
                EXPECT_NEAR((*trace.target[hip] - q0) * sign, sample.angle_rad, 1e-4);
                EXPECT_NEAR(
                    -sign * (*trace.target[knee] - *trace.target[hip]), kDelta[side], 1e-12);
                EXPECT_NEAR(*trace.target_velocity[hip], sign * sample.velocity_rad_s, 1e-12);
                const auto command = feedback.motor(hip).control_torque();
                EXPECT_LE(std::abs(command), 28.);
                if (swept_at != tick) {
                    EXPECT_LE(std::abs(command - last_command), .18000000001);
                }
            }
            if (*trace.state == kComplete) {
                if (!complete_at)
                    complete_at = tick;
                EXPECT_NEAR((*trace.position)[hip], q0, .01);
                EXPECT_TRUE(std::isnan(feedback.motor(hip).control_torque()));
                EXPECT_TRUE(std::isnan(feedback.motor(knee).control_torque()));
                EXPECT_TRUE(feedback.commanded_disabled(hip));
                EXPECT_TRUE(feedback.commanded_disabled(knee));
                EXPECT_EQ(*trace.run_id, 1u);
                if (tick - complete_at >= 10)
                    throw StopExecutor{};
            }

            if (swept_at && !checked_large_error && tick == swept_at + 5) {
                EXPECT_GT(std::abs(*trace.pd[hip]), 400.);
                checked_large_error = true;
            }
            for (const auto i : {hip, knee})
                follow_target(trace, feedback, i);
            if (swept_at && !checked_large_error && tick >= swept_at) {
                for (const auto i : {hip, knee})
                    feedback.position[i] -= sign * .7 * static_cast<double>(tick - swept_at + 1);
            }
            last_command = feedback.motor(hip).control_torque();
        });
        EXPECT_GT(complete_at, 0u);
        EXPECT_NEAR(peak_travel, 4. * kPi, 1e-4);
        EXPECT_EQ(stage_mask, 0xfff);
        EXPECT_TRUE(saw_varying_gravity);
        EXPECT_TRUE(checked_large_error);
    }
}

TEST(WheelLegCommonTurn, FeedbackAndRemoteFaultsWithdrawBothCommands) {
    for (int fault : {2, 3, 7, 8}) {
        SCOPED_TRACE(fault);
        run_sweep(0, "common_turn", [&](const auto& trace, auto& feedback, std::size_t tick) {
            feedback.position = {1.6, 1.6 + kDelta[0], -1.6, -1.6 - kDelta[1]};
            if (tick == 0)
                feedback.left = feedback.right = Switch::DOWN;
            if (tick == 1)
                feedback.left = feedback.right = Switch::MIDDLE;
            if (tick == 3) {
                EXPECT_EQ(*trace.state, kAligning);
                if (fault == 2)
                    feedback.stale_joint = true;
                if (fault == 3)
                    feedback.velocity[0] = 5.5;
                if (fault == 7)
                    feedback.left = Switch::DOWN;
                if (fault == 8)
                    feedback.stale_attitude = true;
            }
            if (tick == 4) {
                EXPECT_EQ(*trace.state, kFault);
                EXPECT_EQ(*trace.fault, fault);
                EXPECT_TRUE(std::isnan(feedback.motor(0).control_torque()));
                EXPECT_TRUE(std::isnan(feedback.motor(1).control_torque()));
                EXPECT_TRUE(feedback.commanded_disabled(0));
                EXPECT_TRUE(feedback.commanded_disabled(1));
                feedback.stale_joint = feedback.stale_attitude = false;
                feedback.velocity[0] = 0.;
                feedback.left = feedback.right = Switch::MIDDLE;
            }
            if (tick == 5) {
                EXPECT_EQ(*trace.state, kFault);
                feedback.left = feedback.right = Switch::DOWN;
            }
            if (tick == 6) {
                EXPECT_EQ(*trace.state, kDisabled);
                EXPECT_EQ(*trace.fault, 0);
                EXPECT_EQ(*trace.stage, -1);
                EXPECT_TRUE(std::isnan(feedback.motor(0).control_torque()));
                feedback.left = feedback.right = Switch::MIDDLE;
            }
            if (tick == 7) {
                EXPECT_EQ(*trace.state, kArming);
                EXPECT_EQ(*trace.run_id, 2u);
                throw StopExecutor{};
            }
        });
    }
}

TEST(WheelLegCommonTurn, DriveDisableStopsDuringRotation) {
    bool interrupted = false;
    run_sweep(1, "common_turn", [&](const auto& trace, auto& feedback, std::size_t tick) {
        if (tick == 0) {
            feedback.position = {1.6, 1.6 + kDelta[0], -1.6, -1.6 - kDelta[1]};
            feedback.left = feedback.right = Switch::DOWN;
        } else if (tick == 1) {
            feedback.left = feedback.right = Switch::MIDDLE;
        }
        if (*trace.state == kSweeping && *trace.elapsed >= .1) {
            feedback.disabled_drive = true;
            interrupted = true;
        }
        if (*trace.state == kFault) {
            EXPECT_TRUE(interrupted);
            EXPECT_EQ(*trace.fault, 2);
            EXPECT_TRUE(std::isnan(feedback.motor(2).control_torque()));
            EXPECT_TRUE(std::isnan(feedback.motor(3).control_torque()));
            throw StopExecutor{};
        }
        for (const auto i : {2u, 3u})
            follow_target(trace, feedback, i);
    });
    EXPECT_TRUE(interrupted);
}

TEST(WheelLegCommonTurn, ExistingPositionAndTorqueSweepsStillRun) {
    for (const std::string mode : {"position_pd", "torque_open_loop"}) {
        SCOPED_TRACE(mode);
        bool excited = false;
        run_sweep(1, mode, [&](const auto& trace, auto& feedback, std::size_t tick) {
            if (tick == 0) {
                feedback.position = {-.385165, .258526, .385171, -.258560};
                feedback.left = feedback.right = Switch::DOWN;
            } else if (tick == 1) {
                feedback.left = feedback.right = Switch::MIDDLE;
            }
            EXPECT_EQ(*trace.fault, 0);
            EXPECT_EQ(*trace.open_loop, mode == "torque_open_loop");
            if (*trace.state == kSweeping && *trace.elapsed >= 1.) {
                excited = true;
                EXPECT_TRUE(std::isfinite(feedback.motor(2).control_torque()));
                EXPECT_TRUE(std::isfinite(feedback.motor(3).control_torque()));
                EXPECT_EQ(std::isnan(*trace.target[2]), mode == "torque_open_loop");
                EXPECT_EQ(std::isnan(*trace.target[3]), mode == "torque_open_loop");
                throw StopExecutor{};
            }
            for (const auto i : {2u, 3u})
                follow_target(trace, feedback, i);
            if (mode == "position_pd" && *trace.state == kSweeping)
                feedback.position[3] = std::max(feedback.position[3], feedback.position[2] - 1.42);
        });
        EXPECT_TRUE(excited);
    }
}

} // namespace
