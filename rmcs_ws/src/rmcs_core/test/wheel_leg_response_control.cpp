#include <atomic>
#include <cmath>
#include <limits>
#include <string>
#include <thread>
#include <vector>

#include "executor.hpp"
#include <eigen3/Eigen/Geometry>
#include <gtest/gtest.h>
#include <pluginlib/class_loader.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rmcs_msgs/switch.hpp>

#include "controller/chassis/wheel_leg/joint_coordinates.hpp"
#include "identification/wheel_leg_response_compensation.hpp"
#include "identification/wheel_leg_response_control.hpp"
#include "identification/wheel_leg_response_plan.hpp"
#include "identification/wheel_leg_response_session.hpp"

namespace {
using namespace rmcs_core::controller::identification;

TEST(WheelLegResponse, DeploymentCadenceAndReset) {
    ResponseControlClock clock;
    int reference = 0, pd = 0;
    for (int tick = 0; tick < 1000; ++tick) {
        const auto step = clock.update(tick);
        reference += step.reference;
        pd += step.pd;
    }
    EXPECT_EQ(reference, 50);
    EXPECT_EQ(pd, 200);
    EXPECT_THROW(clock.update(999), std::invalid_argument);
    clock.reset();
    EXPECT_TRUE(clock.update(0).pd);
}

TEST(WheelLegResponse, TorqueComponentsAndContinuousTargets) {
    const auto torque = response_torque(20., 19.9, 2., 7.);
    EXPECT_NEAR(torque.pd, 5., 1e-10);
    EXPECT_DOUBLE_EQ(torque.compensation, 7.);
    EXPECT_NEAR(torque.total, 12., 1e-10);
    EXPECT_FALSE(torque.saturated);
    const auto saturated = response_torque(20., 0., 0., 10.);
    EXPECT_DOUBLE_EQ(saturated.pd, 1600.);
    EXPECT_DOUBLE_EQ(saturated.limited, 40.);
    EXPECT_TRUE(saturated.saturated);
    EXPECT_THROW(response_torque(NAN, 0., 0., 0.), std::invalid_argument);
}

TEST(WheelLegResponse, ThermalExposurePersistsAcrossLowLoadSegments) {
    ResponseThermalGuard guard({70., 30., 1., 45., .02, 10000.});
    EXPECT_EQ(guard.update(.01, 40., 10., 30., 30.), ResponseThermalGuard::Stop::kNone);
    EXPECT_EQ(guard.update(.01, 80., 0., 30., 30.), ResponseThermalGuard::Stop::kNone);
    EXPECT_EQ(guard.update(.01, 40., 10., 30., 30.), ResponseThermalGuard::Stop::kSmallAngle);
    EXPECT_DOUBLE_EQ(guard.dose(), 2.);
    EXPECT_EQ(guard.update(.01, 80., 0., 20., 20.), ResponseThermalGuard::Stop::kSmallAngle);
}

TEST(WheelLegResponse, ThermalTemperatureDoseAndInvalidFeedbackStop) {
    ResponseThermalGuard temperature({70., 30., 1., 45., 1., 10000.});
    EXPECT_EQ(temperature.update(.01, 80., 0., 70., 30.), ResponseThermalGuard::Stop::kTemperature);
    ResponseThermalGuard dose({70., 30., 1., 45., 1., 1.});
    EXPECT_EQ(dose.update(.01, 80., 10., 30., 30.), ResponseThermalGuard::Stop::kDose);
    ResponseThermalGuard invalid({70., 30., 1., 45., 1., 10000.});
    EXPECT_EQ(invalid.update(.01, 80., 0., NAN, 30.), ResponseThermalGuard::Stop::kInvalidFeedback);
    ResponseThermalGuard high({70., 30., .01, 45., 1., 10000.});
    EXPECT_EQ(high.update(.01, 80., 30., 30., 30.), ResponseThermalGuard::Stop::kHighTorque);
}

TEST(WheelLegResponse, CompensationMatchesModelAndSeparatesInactiveSide) {
    const std::array<double, 4> q{12., 12.6, -12., -12.6};
    const auto expected = rmcs_core::controller::chassis::gas_spring_compensation(q, .5);
    ResponseSpringCompensation compensation({.5, 40., 100000.});
    const auto result = compensation.update(q, 0, true, .005);
    ASSERT_TRUE(result.valid);
    for (int i = 0; i < 2; ++i) {
        EXPECT_DOUBLE_EQ(result.requested[i], expected.torque[i]);
        EXPECT_NEAR(result.applied[i], std::clamp(expected.torque[i], -40., 40.), 1e-12);
    }
    EXPECT_DOUBLE_EQ(result.applied[2], 0.);
    EXPECT_DOUBLE_EQ(result.applied[3], 0.);
    EXPECT_DOUBLE_EQ(result.beta_deg[0], expected.beta_deg[0]);
}

TEST(WheelLegResponse, CompensationRampsCapsAndResetsImmediately) {
    const std::array<double, 4> q{0., .6, 0., -.6};
    ResponseSpringCompensation compensation({1., 1., 10.});
    auto result = compensation.update(q, 0, true, .005);
    ASSERT_TRUE(result.valid);
    for (int i = 0; i < 2; ++i) {
        EXPECT_LE(std::abs(result.applied[i]), .05 + 1e-12);
        EXPECT_TRUE(result.limited[i]);
    }
    for (int tick = 0; tick < 100; ++tick)
        result = compensation.update(q, 0, true, .005);
    for (int i = 0; i < 2; ++i)
        EXPECT_LE(std::abs(result.applied[i]), 1.);
    result = compensation.update(q, 0, false, .005);
    EXPECT_TRUE(result.valid);
    for (double torque : result.applied)
        EXPECT_DOUBLE_EQ(torque, 0.);
    result = compensation.update(q, 0, true, .005);
    EXPECT_LE(std::abs(result.applied[0]), .05 + 1e-12);
    EXPECT_FALSE(compensation.update({0., 100., 0., -.6}, 0, true, .005).valid);
    result = compensation.update(q, 0, true, .005);
    EXPECT_LE(std::abs(result.applied[0]), .05 + 1e-12);
}

TEST(WheelLegResponse, CompensationRejectsInvalidConfigurationAndFeedback) {
    EXPECT_THROW(ResponseSpringCompensation({1.1, 10., 1.}), std::invalid_argument);
    EXPECT_THROW(ResponseSpringCompensation({1., 41., 1.}), std::invalid_argument);
    ResponseSpringCompensation compensation({0., 10., 1.});
    EXPECT_FALSE(compensation.update({NAN, .6, 0., -.6}, 0, true, .005).valid);
    EXPECT_FALSE(compensation.update({0., .6, 0., -.6}, 2, true, .005).valid);
    const auto result = compensation.update({0., .6, 0., -.6}, 0, true, .005);
    ASSERT_TRUE(result.valid);
    for (double torque : result.applied)
        EXPECT_DOUBLE_EQ(torque, 0.);
}

TEST(WheelLegResponse, CompensationIsInvariantToCommonTurnsOnBothSides) {
    const std::array<double, 4> q{0., .6, 0., -.6};
    const std::array<double, 4> turned{20., 20.6, -20., -20.6};
    for (int side : {0, 1}) {
        ResponseSpringCompensation first({1., 40., 100000.});
        ResponseSpringCompensation second({1., 40., 100000.});
        const auto a = first.update(q, side, true, .005);
        const auto b = second.update(turned, side, true, .005);
        ASSERT_TRUE(a.valid);
        ASSERT_TRUE(b.valid);
        for (int i = 0; i < 4; ++i)
            EXPECT_NEAR(a.applied[i], b.applied[i], 1e-10);
        EXPECT_LT(a.requested[2 * side] * a.requested[2 * side + 1], 0.);
    }
}
TEST(WheelLegResponse, SessionCapturesOnceThenRequiresContinuousCoolLowLoad) {
    using Phase = ResponseSession::Phase;
    ResponseSession session({1., .02, .03, 1., .02, 1., 35.});
    ResponseSession::Feedback feedback{true, false, false, false, false, 30.};
    EXPECT_EQ(session.update(.01, true, false, feedback), Phase::kArming);
    EXPECT_TRUE(session.drive_requested());
    feedback.drive_ready = true;
    EXPECT_EQ(session.update(.01, true, false, feedback), Phase::kPrepare);
    feedback.prepared = true;
    session.update(.01, true, false, feedback);
    EXPECT_EQ(session.update(.01, true, false, feedback), Phase::kCapture);
    EXPECT_TRUE(session.capture_active());
    for (int i = 0; i < 3; ++i)
        session.update(.01, true, false, feedback);
    EXPECT_EQ(session.phase(), Phase::kUnload);
    feedback.unloaded = true;
    EXPECT_EQ(session.update(.01, true, false, feedback), Phase::kCooldown);
    EXPECT_FALSE(session.drive_requested());
    feedback.drive_ready = false;
    session.update(.01, true, false, feedback);
    feedback.temperature = 40.;
    session.update(.01, true, false, feedback);
    feedback.temperature = 30.;
    EXPECT_EQ(session.update(.01, true, false, feedback), Phase::kCooldown);
    EXPECT_EQ(session.update(.01, true, false, feedback), Phase::kComplete);
    EXPECT_EQ(session.update(.01, true, false, feedback), Phase::kComplete);
    EXPECT_EQ(session.update(.01, true, true, feedback), Phase::kIdle);
    EXPECT_FALSE(session.drive_requested());
}

TEST(WheelLegResponse, SessionTimeoutAndSafetyFaultRetryFromCurrentInputs) {
    using Phase = ResponseSession::Phase;
    using Fault = ResponseSession::Fault;
    const ResponseSessionConfig config{.03, .01, .01, .03, .01, .03, 35.};
    ResponseSession::Feedback feedback{true, true, false, true, false, 30.};
    ResponseSession session(config);
    for (int i = 0; i < 4; ++i)
        session.update(.01, true, false, feedback);
    ASSERT_EQ(session.phase(), Phase::kUnload);
    for (int i = 0; i < 3; ++i)
        session.update(.01, true, false, feedback);
    EXPECT_EQ(session.fault(), Fault::kUnloadTimeout);
    EXPECT_FALSE(session.drive_requested());
    session.update(.01, false, true, feedback);
    EXPECT_EQ(session.update(.01, true, false, feedback), Phase::kArming);
    ResponseSession hot(config);
    feedback.thermal_stop = true;
    EXPECT_EQ(hot.update(.01, true, false, feedback), Phase::kFault);
    EXPECT_EQ(hot.fault(), Fault::kThermal);
    EXPECT_FALSE(hot.drive_requested());
    feedback.thermal_stop = false;
    EXPECT_EQ(hot.update(.01, true, false, feedback), Phase::kArming);
}

TEST(WheelLegResponse, SessionRejectsLossAndNeverWaitsForeverForTarget) {
    using Phase = ResponseSession::Phase;
    using Fault = ResponseSession::Fault;
    const ResponseSessionConfig config{.03, .01, .01, .03, .01, .03, 35.};
    ResponseSession::Feedback feedback{true, true, false, false, false, 30.};
    ResponseSession session(config);
    for (int i = 0; i < 5; ++i)
        session.update(.01, true, false, feedback);
    EXPECT_EQ(session.fault(), Fault::kPrepareTimeout);
    ResponseSession lost(config);
    lost.update(.01, true, false, feedback);
    lost.update(.01, true, false, feedback);
    feedback.drive_ready = false;
    EXPECT_EQ(lost.update(.01, true, false, feedback), Phase::kFault);
    EXPECT_EQ(lost.fault(), Fault::kDrive);
    ResponseSession invalid(config);
    feedback.valid = false;
    invalid.update(.01, true, false, feedback);
    EXPECT_EQ(invalid.fault(), Fault::kFeedback);
}

TEST(WheelLegResponse, SessionArmingCooldownAndClockAreBounded) {
    using Phase = ResponseSession::Phase;
    using Fault = ResponseSession::Fault;
    const ResponseSessionConfig config{.03, .01, .01, .03, .01, .03, 35.};
    ResponseSession::Feedback feedback{true, false, false, true, true, 40.};
    ResponseSession arming(config);
    for (int i = 0; i < 4; ++i)
        arming.update(.01, true, false, feedback);
    EXPECT_EQ(arming.fault(), Fault::kPrepareTimeout);
    ResponseSession cooling(config);
    feedback.drive_ready = true;
    for (int i = 0; i < 5; ++i)
        cooling.update(.01, true, false, feedback);
    ASSERT_EQ(cooling.phase(), Phase::kCooldown);
    for (int i = 0; i < 3; ++i)
        cooling.update(.01, true, false, feedback);
    EXPECT_EQ(cooling.fault(), Fault::kCooldownTimeout);
    ResponseSession clock(config);
    clock.update(NAN, true, false, feedback);
    EXPECT_EQ(clock.fault(), Fault::kClock);
    EXPECT_THROW(ResponseSession({.01, .02, .01, .03, .01, .03, 35.}), std::invalid_argument);
}
TEST(WheelLegResponse, TrialsCoverContinuousTurnsBoundsAndValidation) {
    const auto trials = response_trials();
    bool positive = false, negative = false, minimum = false, validation = false;
    for (const auto& trial : trials) {
        validation |= trial.validation;
        for (int sample = 0; sample <= 1000; ++sample) {
            const auto pose = trial.sample(trial.duration * sample / 1000.);
            EXPECT_GE(pose.beta, 40. - 1e-10);
            EXPECT_LE(pose.beta, 110. + 1e-10);
            minimum |= pose.beta <= 40. + 1e-8;
            for (int side : {0, 1})
                EXPECT_TRUE(std::isfinite(response_delta(pose.beta, side)));
        }
        if (trial.kind == 0) {
            const auto end = trial.sample(trial.duration);
            positive |= end.hip > 12.;
            negative |= end.hip < -12.;
        }
    }
    EXPECT_TRUE(positive && negative && minimum && validation);
}

class ResponseFeedbackFixture : public rmcs_executor::Component {
public:
    ResponseFeedbackFixture() {
        register_output("/remote/switch/left", left_, rmcs_msgs::Switch::MIDDLE);
        register_output("/remote/switch/right", right_, rmcs_msgs::Switch::MIDDLE);
        register_output("/wheel_leg/dr16_fresh", remote_, true);
        register_output("/wheel_leg/dm_control_ready", ready_, true);
        for (int i = 0; i < 6; ++i) {
            const auto prefix =
                std::string{"/wheel_leg/"} + rmcs_core::controller::chassis::kMotorNames[i];
            register_output(
                prefix + "/angle", q_[i],
                i < 4 ? rmcs_core::controller::chassis::full_vehicle_calibration110::
                                kLegModelOffsets[i]
                            - (i % 2 ? (i == 1 ? 1. : -1.) * response_delta(80., i / 2) : 0.)
                      : 0.);
            register_output(prefix + "/velocity", dq_[i], 0.);
            register_output(prefix + "/torque", torque_[i], 0.);
            register_output(prefix + "/max_torque", cap_[i], i < 4 ? 40. : 4.5);
            register_output(prefix + "/feedback_steady_ns", stamp_[i], std::uint64_t{0});
            if (i < 4) {
                register_output(prefix + "/feedback_sequence", seq_[i], std::uint64_t{0});
                register_output(prefix + "/angle_wrap_span", span_[i], 2. * std::numbers::pi);
                register_output(prefix + "/temperature_mos", mos_[i], 25.);
                register_output(prefix + "/temperature_rotor", rotor_[i], 25.);
                register_output(prefix + "/tau_frame_api", tx_torque_[i], 0.);
                register_output(prefix + "/tx_kind", tx_kind_[i], 1);
                register_output(prefix + "/tx_queued_steady_ns", tx_ns_[i], std::uint64_t{0});
                register_output(prefix + "/tx_sequence", tx_seq_[i], std::uint64_t{0});
            }
        }
        register_output("/wheel_leg/imu/quaternion", quaternion_, Eigen::Quaterniond::Identity());
        register_output("/wheel_leg/imu/angular_velocity", gyro_, Eigen::Vector3d::Zero());
        register_output("/wheel_leg/imu/acceleration", acceleration_, Eigen::Vector3d::Zero());
        register_output("/wheel_leg/imu/last_steady_ns", imu_ns_, std::uint64_t{0});
    }
    void update() override {
        *left_ = down ? rmcs_msgs::Switch::DOWN : rmcs_msgs::Switch::MIDDLE;
        *right_ = down || intermediate ? rmcs_msgs::Switch::DOWN : rmcs_msgs::Switch::MIDDLE;
        *remote_ = remote;
        const auto now = std::chrono::duration_cast<std::chrono::nanoseconds>(
                             std::chrono::steady_clock::now().time_since_epoch())
                             .count();
        for (auto& stamp : stamp_)
            *stamp = now;
        for (auto& sequence : seq_)
            ++*sequence;
    }
    std::atomic<bool> down{false}, intermediate{false}, remote{true};

private:
    OutputInterface<rmcs_msgs::Switch> left_, right_;
    OutputInterface<bool> remote_, ready_;
    std::array<OutputInterface<double>, 6> q_, dq_, torque_, cap_;
    std::array<OutputInterface<double>, 4> span_, mos_, rotor_;
    std::array<OutputInterface<std::uint64_t>, 6> stamp_;
    std::array<OutputInterface<std::uint64_t>, 4> seq_;
    std::array<OutputInterface<double>, 4> tx_torque_;
    std::array<OutputInterface<int>, 4> tx_kind_;
    std::array<OutputInterface<std::uint64_t>, 4> tx_ns_, tx_seq_;
    OutputInterface<Eigen::Quaterniond> quaternion_;
    OutputInterface<Eigen::Vector3d> gyro_, acceleration_;
    OutputInterface<std::uint64_t> imu_ns_;
};

class ResponseCommandFixture : public rmcs_executor::Component {
public:
    ResponseCommandFixture() {
        register_input("/wheel_leg/enable_request", enable_);
        register_input("/wheel_leg/response/fault", fault_);
        register_input("/wheel_leg/response/capture", capture_);
        register_input("/wheel_leg/left_hip_joint/control_torque", torque_);
    }
    void update() override {
        enabled = *enable_;
        fault = *fault_;
        torque = *torque_;
        capture = *capture_;
    }
    std::atomic<bool> enabled{false};
    std::atomic<int> fault{0};
    std::atomic<double> torque{0.};
    std::atomic<bool> capture{false};

private:
    InputInterface<bool> enable_;
    InputInterface<int> fault_;
    InputInterface<double> torque_;
    InputInterface<bool> capture_;
};

TEST(WheelLegResponse, EveryProfileConstructsWithStrictRecorderWithoutHardware) {
    for (const auto profile : {"horizontal", "vertical", "horizontal-spring", "vertical-spring"}) {
        const std::string base = std::string{RMCS_BRINGUP_CONFIG_DIR} + "/wheel-leg-response.yaml";
        const std::string overlay =
            std::string{RMCS_BRINGUP_CONFIG_DIR} + "/wheel-leg-response-" + profile + ".yaml";
        const std::vector<std::string> args{
            "response_config_test", "--ros-args", "--params-file", base, "--params-file", overlay};
        std::vector<const char*> argv;
        for (const auto& arg : args)
            argv.push_back(arg.c_str());
        rclcpp::init(argv.size(), argv.data());
        {
            pluginlib::ClassLoader<rmcs_executor::Component> loader{
                "rmcs_executor", "rmcs_executor::Component"};
            rmcs_executor::Component::initializing_component_name = "response";
            auto controller = loader.createSharedInstance(
                "rmcs_core::controller::identification::WheelLegResponseController");
            rmcs_executor::Component::initializing_component_name = "response_feedback";
            auto feedback = std::make_shared<ResponseFeedbackFixture>();
            rmcs_executor::Component::initializing_component_name = "response_collector";
            auto collector = loader.createSharedInstance("rmcs_core::debug::ValueCollector");
            rclcpp::executors::SingleThreadedExecutor ros_executor;
            rmcs_executor::Executor executor{"rmcs_executor", ros_executor};
            executor.add_component(feedback);
            executor.add_component(controller);
            executor.add_component(collector);
            EXPECT_NO_THROW(executor.start());
            std::this_thread::sleep_for(std::chrono::milliseconds{30});
            rclcpp::shutdown();
        }
        rclcpp::shutdown();
    }
}

TEST(WheelLegResponse, NativePluginPairsRunsResetAndRemoteLossWithoutHardware) {
    for (bool right_side : {false, true}) {
        std::vector<std::string> args{
            "response_test", "--ros-args", "--params-file",
            std::string{RMCS_BRINGUP_CONFIG_DIR} + "/wheel-leg-response.yaml"};
        {
            for (const auto& parameter : {"start_trial:=20", "end_trial:=20"}) {
                args.push_back("-p");
                args.push_back(std::string{"response:"} + parameter);
            }
        }
        args.push_back("-p");
        args.push_back(right_side ? "response:side:=1" : "response:side:=0");
        std::vector<const char*> argv;
        for (const auto& arg : args)
            argv.push_back(arg.c_str());
        rclcpp::init(argv.size(), argv.data());
        {
            rclcpp::executors::SingleThreadedExecutor ros_executor;
            pluginlib::ClassLoader<rmcs_executor::Component> loader{
                "rmcs_executor", "rmcs_executor::Component"};
            rmcs_executor::Executor executor{"rmcs_executor", ros_executor};
            rmcs_executor::Component::initializing_component_name = "response_feedback";
            auto feedback = std::make_shared<ResponseFeedbackFixture>();
            rmcs_executor::Component::initializing_component_name = "response";
            auto controller = loader.createSharedInstance(
                "rmcs_core::controller::identification::WheelLegResponseController");
            rmcs_executor::Component::initializing_component_name = "response_command";
            auto command = std::make_shared<ResponseCommandFixture>();
            executor.add_component(feedback);
            executor.add_component(controller);
            executor.add_component(command);
            executor.start();
            std::this_thread::sleep_for(std::chrono::milliseconds{100});
            EXPECT_TRUE(command->enabled.load());
            EXPECT_EQ(command->fault.load(), 0);
            {
                std::this_thread::sleep_for(std::chrono::milliseconds{4600});
                EXPECT_TRUE(command->capture.load());
                EXPECT_EQ(command->fault.load(), 0);
            }
            feedback->down = true;
            std::this_thread::sleep_for(std::chrono::milliseconds{20});
            EXPECT_FALSE(command->enabled.load());
            EXPECT_DOUBLE_EQ(command->torque.load(), 0.);
            feedback->down = false;
            feedback->intermediate = true;
            std::this_thread::sleep_for(std::chrono::milliseconds{20});
            EXPECT_FALSE(command->enabled.load());
            EXPECT_EQ(command->fault.load(), 0);
            feedback->intermediate = false;
            std::this_thread::sleep_for(std::chrono::milliseconds{20});
            EXPECT_TRUE(command->enabled.load());
            feedback->remote = false;
            std::this_thread::sleep_for(std::chrono::milliseconds{20});
            EXPECT_FALSE(command->enabled.load());
            { EXPECT_EQ(command->fault.load(), 103); }
            feedback->remote = true;
            std::this_thread::sleep_for(std::chrono::milliseconds{20});
            EXPECT_TRUE(command->enabled.load());
            EXPECT_EQ(command->fault.load(), 0);
            rclcpp::shutdown();
        }
    }
}
} // namespace
