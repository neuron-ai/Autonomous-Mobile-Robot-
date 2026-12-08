from enum import Enum
from math import isfinite


class State(str, Enum):
    DISARMED = "DISARMED"
    IDLE = "IDLE"
    MANUAL = "MANUAL"
    AUTONOMOUS = "AUTONOMOUS"
    TRANSITION = "TRANSITION"
    FAULT = "FAULT"
    ESTOP = "ESTOP"


class Ownership:
    def __init__(self):
        self.state = State.DISARMED
        self.deadline = 0.0

    def arm(self, authorized, protected):
        if self.state == State.DISARMED and authorized and protected:
            self.state = State.IDLE
        return self.state == State.IDLE

    def acquire(self, owner, now, authorized):
        if not authorized or self.state != State.IDLE:
            return False
        if owner not in (State.MANUAL, State.AUTONOMOUS):
            return False
        self.state = owner
        self.deadline = now + 0.25
        return True

    def command(self, owner, now, linear, angular, protected):
        self.poll(now, protected)
        if owner != self.state or owner not in (State.MANUAL, State.AUTONOMOUS):
            return False
        if not (isfinite(linear) and isfinite(angular) and
                abs(linear) <= 0.5 and abs(angular) <= 2.0):
            self.state = State.FAULT
            return False
        self.deadline = now + 0.25
        return True

    def poll(self, now, protected):
        if self.state in (State.IDLE, State.MANUAL, State.AUTONOMOUS) and not protected:
            self.state = State.FAULT
        elif self.state in (State.MANUAL, State.AUTONOMOUS) and now >= self.deadline:
            self.release()

    def release(self):
        if self.state == State.AUTONOMOUS:
            self.state = State.TRANSITION
        elif self.state in (State.IDLE, State.MANUAL):
            self.state = State.DISARMED

    def terminal(self, stationary):
        if self.state == State.TRANSITION and stationary:
            self.state = State.DISARMED

    def estop(self):
        self.state = State.ESTOP
