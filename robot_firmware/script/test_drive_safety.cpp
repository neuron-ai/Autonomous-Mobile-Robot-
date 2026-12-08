#include "drive_safety.hpp"
#include <cassert>
#include <limits>
#include <initializer_list>

struct FakeMotor {
    bool enabled = false;
    bool responsive = true;
    bool writes_ok = true;
    int left = 0;
    int right = 0;
    bool connect() { return responsive; }
    bool clearAlarm() { return responsive; }
    bool setAccelTime(int, int) { return responsive; }
    bool setDecelTime(int, int) { return responsive; }
    bool setMode(int) { return responsive; }
    bool disableMotor() { enabled = false; return responsive; }
    bool enableMotor() { enabled = responsive && enable_ok; return enabled; }
    bool enable_ok = true;
    bool setRPM(int l, int r) {
        if (!responsive || !writes_ok) return false;
        left = l;
        right = r;
        return true;
    }
};

int main() {
    FakeMotor motor;
    DriveSafety<FakeMotor> safety(motor);
    const DriveSafety<FakeMotor>::Clock::time_point now;
    using namespace std::chrono_literals;
    using ArmResult = DriveSafety<FakeMotor>::ArmResult;
    assert(safety.arm(now, true) == ArmResult::Faulted);
    assert(safety.recover() && !motor.enabled);
    assert(safety.arm(now, false) == ArmResult::Unauthorized && !motor.enabled);
    assert(safety.arm(now, true) == ArmResult::Armed);
    assert(safety.arm(now + 200ms, true) == ArmResult::AlreadyArmed);
    assert(safety.command(0.2, 0, .085, .51, now));
    assert(motor.left > 0 && motor.right == -motor.left);
    safety.poll(now + 250ms);
    assert(!motor.enabled && motor.left == 0);
    assert(!safety.command(.2, 0, .085, .51, now + 251ms));
    for (double bad : {std::numeric_limits<double>::quiet_NaN(),
                       std::numeric_limits<double>::infinity(), 0.6}) {
        assert(safety.arm(now, true) == ArmResult::Armed);
        assert(!safety.command(bad, 0, .085, .51, now));
        assert(!motor.enabled);
    }
    assert(safety.arm(now, true) == ArmResult::Armed);
    motor.writes_ok = false;
    assert(!safety.command(.2, 0, .085, .51, now));
    assert(safety.faulted() && !motor.enabled && safety.arm(now, true) == ArmResult::Faulted);
    assert(!safety.recover());
    motor.writes_ok = true;
    assert(safety.recover() && !motor.enabled);
    assert(safety.arm(now, true) == ArmResult::Armed);
    assert(safety.stop() && !motor.enabled && motor.left == 0 && motor.right == 0);
    motor.enable_ok = false;
    assert(safety.arm(now, true) == ArmResult::CommunicationFailed);
    assert(safety.faulted() && !safety.armed() && !motor.enabled);
    motor.enable_ok = true;
    assert(safety.recover());
    motor.writes_ok = false;
    assert(safety.arm(now, true) == ArmResult::CommunicationFailed);
    assert(safety.faulted() && !safety.armed() && !motor.enabled);
}
