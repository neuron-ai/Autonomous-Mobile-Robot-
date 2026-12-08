import time
import math

import rclpy
from rclpy.node import Node
from rclpy.clock import Clock
from rclpy.clock_type import ClockType
from rclpy.qos import qos_profile_sensor_data

from geometry_msgs.msg import Twist
from std_msgs.msg import String


class MotionSupervisor(Node):

    def __init__(self):
        super().__init__("motion_supervisor")

        # ================= CONFIGURATION =================

        self.nav_timeout = 0.25
        self.manual_timeout = 0.50

        self.max_linear = 0.5
        self.max_angular = 2.0

        self.nav_cmd = Twist()
        self.manual_cmd = Twist()

        self.nav_time = None
        self.manual_time = None

        self.active_source = "IDLE"

        # ================= SUBSCRIBERS =================

        self.nav_sub = self.create_subscription(
            Twist,
            "/test/cmd_vel_nav",
            self.nav_callback,
            qos_profile_sensor_data
        )

        self.manual_sub = self.create_subscription(
            Twist,
            "/test/cmd_vel_manual",
            self.manual_callback,
            qos_profile_sensor_data
        )

        # ================= PUBLISHERS =================

        self.cmd_pub = self.create_publisher(
            Twist,
            "/test/cmd_vel_selected",
            1
        )

        self.status_pub = self.create_publisher(
            String,
            "/test/motion/status",
            1
        )

        # ================= TIMER (20 Hz) =================

        self.steady_clock = Clock(
            clock_type=ClockType.STEADY_TIME
        )

        self.timer = self.create_timer(
            0.05,
            self.update,
            clock=self.steady_clock
        )

        self.get_logger().info("Motion Supervisor Started")
        self.get_logger().info("Navigation Priority: HIGH")
        self.get_logger().info("Manual Priority: LOW")
        self.get_logger().info("Mode: Isolated test")

    # ================= VALIDATION =================

    def validate_command(self, msg):

        values = [
            msg.linear.x,
            msg.linear.y,
            msg.linear.z,
            msg.angular.x,
            msg.angular.y,
            msg.angular.z
        ]

        if not all(math.isfinite(v) for v in values):
            return False

        if any(v != 0.0 for v in [
            msg.linear.y,
            msg.linear.z,
            msg.angular.x,
            msg.angular.y
        ]):
            return False

        if abs(msg.linear.x) > self.max_linear:
            return False

        if abs(msg.angular.z) > self.max_angular:
            return False

        return True

    # ================= NAVIGATION CALLBACK =================

    def nav_callback(self, msg):

        # Discard previously received manual commands.
        self.manual_time = None
        self.manual_cmd = Twist()

        self.nav_time = time.monotonic()

        if not self.validate_command(msg):
            self.nav_cmd = Twist()
            self.get_logger().warn(
                "Invalid navigation command rejected"
            )
            return

        self.nav_cmd = msg

    # ================= MANUAL CALLBACK =================

    def manual_callback(self, msg):

        now = time.monotonic()

        # Navigation always has priority.
        if self.is_nav_active(now):
            return

        self.manual_time = now

        if not self.validate_command(msg):
            self.manual_cmd = Twist()
            self.get_logger().warn(
                "Invalid manual command rejected"
            )
            return

        self.manual_cmd = msg

    # ================= COMMAND FRESHNESS =================

    def is_nav_active(self, now):

        return (
            self.nav_time is not None
            and now - self.nav_time < self.nav_timeout
        )

    def is_manual_active(self, now):

        return (
            self.manual_time is not None
            and now - self.manual_time < self.manual_timeout
        )

    # ================= PRIORITY SELECTION =================

    def update(self):

        now = time.monotonic()

        # Priority 1: Navigation
        if self.is_nav_active(now):

            selected_cmd = self.nav_cmd
            source = "NAVIGATION"

        # Priority 2: Manual teleop
        elif self.is_manual_active(now):

            selected_cmd = self.manual_cmd
            source = "MANUAL"

        # Priority 3: Stop
        else:

            selected_cmd = Twist()
            source = "IDLE"

        self.cmd_pub.publish(selected_cmd)

        # Log only when the source changes.
        if source != self.active_source:

            self.get_logger().info(
                f"Motion source: {self.active_source} -> {source}"
            )

            self.active_source = source

        self.status_pub.publish(
            String(data=self.active_source)
        )


# ================= MAIN =================

def main(args=None):

    rclpy.init(args=args)

    node = MotionSupervisor()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()