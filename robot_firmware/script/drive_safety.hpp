#pragma once
#include <chrono>
#include <cmath>

template<class Motor>
class DriveSafety {
public:
    using Clock = std::chrono::steady_clock;
    explicit DriveSafety(Motor & motor) : motor_(motor) {}

    bool recover() {
        if (armed_) return false;
        fault_ = true;
        if (motor_.connect() && motor_.disableMotor() && motor_.clearAlarm() &&
            motor_.setAccelTime(200, 200) && motor_.setDecelTime(200, 200) &&
            motor_.setMode(3) && motor_.setRPM(0, 0)) {
            fault_ = false;
            return true;
        }
        stop();
        return false;
    }

    enum class ArmResult { Armed, AlreadyArmed, Unauthorized, Faulted, CommunicationFailed };

    ArmResult arm(Clock::time_point now, bool authorized) {
        poll(now);
        if (!authorized) return ArmResult::Unauthorized;
        if (fault_) return ArmResult::Faulted;
        if (armed_) return ArmResult::AlreadyArmed;
        if (!motor_.setRPM(0, 0) || !motor_.enableMotor()) {
            fail();
            return ArmResult::CommunicationFailed;
        }
        armed_ = true;
        deadline_ = now + lease_;
        return ArmResult::Armed;
    }

    bool stop() {
        armed_ = false;
        const bool zeroed = motor_.setRPM(0, 0);
        const bool disabled = motor_.disableMotor();
        fault_ = fault_ || !zeroed || !disabled;
        return zeroed && disabled;
    }

    void fail() {
        if (!fault_) stop();
        fault_ = true;
    }

    void rejectCommand() {
        if (armed_) stop();
    }

    void poll(Clock::time_point now) {
        if (armed_ && now >= deadline_) stop();
    }

    bool command(double linear, double angular, double radius, double base,
                 Clock::time_point now) {
        poll(now);
        if (!armed_) return false;
        if (!std::isfinite(linear) || !std::isfinite(angular) ||
            std::abs(linear) > 0.5 || std::abs(angular) > 2.0 ||
            !std::isfinite(radius) || radius <= 0 || !std::isfinite(base) || base <= 0) {
            stop();
            return false;
        }
        const double scale = 60.0 / (2.0 * std::acos(-1.0) * radius);
        const double left = (linear - angular * base / 2.0) * scale;
        const double right = -(linear + angular * base / 2.0) * scale;
        if (!std::isfinite(left) || !std::isfinite(right) ||
            std::abs(left) > 3000 || std::abs(right) > 3000) {
            stop();
            return false;
        }
        if (!motor_.setRPM(static_cast<int>(left), static_cast<int>(right))) {
            fail();
            return false;
        }
        deadline_ = now + lease_;
        return true;
    }

    bool armed() const { return armed_; }
    bool faulted() const { return fault_; }

private:
    Motor & motor_;
    bool fault_ = true;
    bool armed_ = false;
    const std::chrono::milliseconds lease_{250};
    Clock::time_point deadline_{};
};
