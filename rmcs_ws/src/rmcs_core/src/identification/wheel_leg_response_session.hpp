#pragma once

#include <array>
#include <cmath>
#include <stdexcept>

namespace rmcs_core::controller::identification {

struct ResponseSessionConfig {
    double prepare_timeout;
    double settle_seconds;
    double capture_seconds;
    double unload_timeout;
    double cooldown_seconds;
    double cooldown_timeout;
    double cooldown_temperature;
    bool cooldown_enabled = true;
};

class ResponseSession {
public:
    enum class Phase { kIdle, kArming, kPrepare, kCapture, kUnload, kCooldown, kComplete, kFault };
    enum class Fault {
        kNone,
        kFeedback,
        kDrive,
        kThermal,
        kPrepareTimeout,
        kUnloadTimeout,
        kCooldownTimeout,
        kClock
    };

    struct Feedback {
        bool valid = false;
        bool drive_ready = false;
        bool thermal_stop = false;
        bool prepared = false;
        bool unloaded = false;
        double temperature = 0.;
    };

    explicit ResponseSession(ResponseSessionConfig config)
        : config_(config) {
        for (const auto value : std::array{
                 config.prepare_timeout, config.settle_seconds, config.capture_seconds,
                 config.unload_timeout, config.cooldown_seconds, config.cooldown_timeout,
                 config.cooldown_temperature})
            if (!std::isfinite(value) || value <= 0.)
                throw std::invalid_argument(
                    "Response session limits must be explicitly configured");
        if (config.settle_seconds >= config.prepare_timeout
            || config.cooldown_seconds >= config.cooldown_timeout)
            throw std::invalid_argument("Response session timeout is shorter than its dwell");
    }

    Phase update(double dt, bool request, bool reset, const Feedback& feedback) {
        if (reset || !request) {
            reset_motion();
            return phase_;
        }
        if (phase_ == Phase::kFault)
            reset_motion();
        if (!std::isfinite(dt) || dt <= 0. || dt > .1)
            return fail(Fault::kClock);
        if (!feedback.valid || !std::isfinite(feedback.temperature))
            return fail(Fault::kFeedback);
        if (feedback.thermal_stop)
            return fail(Fault::kThermal);
        if (phase_ == Phase::kComplete)
            return phase_;
        if (phase_ != Phase::kIdle && phase_ != Phase::kArming && phase_ != Phase::kCooldown
            && !feedback.drive_ready)
            return fail(Fault::kDrive);
        if (phase_ == Phase::kIdle) {
            enter(Phase::kArming);
            return phase_;
        }
        elapsed_ += dt;
        if (phase_ == Phase::kArming) {
            if (elapsed_ >= config_.prepare_timeout)
                return fail(Fault::kPrepareTimeout);
            if (feedback.drive_ready)
                enter(Phase::kPrepare);
        } else if (phase_ == Phase::kPrepare) {
            dwell_ = feedback.prepared ? dwell_ + dt : 0.;
            if (elapsed_ >= config_.prepare_timeout)
                return fail(Fault::kPrepareTimeout);
            if (dwell_ >= config_.settle_seconds)
                enter(Phase::kCapture);
        } else if (phase_ == Phase::kCapture) {
            if (elapsed_ >= config_.capture_seconds)
                enter(Phase::kUnload);
        } else if (phase_ == Phase::kUnload) {
            if (elapsed_ >= config_.unload_timeout)
                return fail(Fault::kUnloadTimeout);
            if (feedback.unloaded)
                enter(config_.cooldown_enabled ? Phase::kCooldown : Phase::kComplete);
        } else if (phase_ == Phase::kCooldown) {
            if (elapsed_ >= config_.cooldown_timeout)
                return fail(Fault::kCooldownTimeout);
            dwell_ = feedback.unloaded && feedback.temperature <= config_.cooldown_temperature
                       ? dwell_ + dt
                       : 0.;
            if (dwell_ >= config_.cooldown_seconds)
                enter(Phase::kComplete);
        }
        return phase_;
    }

    void reset_motion() {
        elapsed_ = dwell_ = 0.;
        fault_ = Fault::kNone;
        phase_ = Phase::kIdle;
    }

    Phase phase() const { return phase_; }
    Fault fault() const { return fault_; }
    double elapsed() const { return elapsed_; }
    bool drive_requested() const {
        return phase_ == Phase::kArming || phase_ == Phase::kPrepare || phase_ == Phase::kCapture
            || phase_ == Phase::kUnload;
    }
    bool capture_active() const { return phase_ == Phase::kCapture; }

private:
    void enter(Phase phase) {
        phase_ = phase;
        elapsed_ = dwell_ = 0.;
    }

    Phase fail(Fault fault) {
        fault_ = fault;
        enter(Phase::kFault);
        return phase_;
    }

    ResponseSessionConfig config_;
    Phase phase_ = Phase::kIdle;
    Fault fault_ = Fault::kNone;
    double elapsed_ = 0., dwell_ = 0.;
};

} // namespace rmcs_core::controller::identification
