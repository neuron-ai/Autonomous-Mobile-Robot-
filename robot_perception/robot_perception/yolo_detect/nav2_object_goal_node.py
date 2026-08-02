#!/usr/bin/env python3

import math
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient

from interfaces.msg import Objects3DInfo
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose

from tf2_ros import Buffer, TransformListener


class Nav2ObjectGoal(Node):

    def __init__(self):
        super().__init__('nav2_object_goal')

        # Parameters
        self.declare_parameter('target_class', 'person')
        self.declare_parameter('goal_offset', 0.5)

        self.target_class = self.get_parameter('target_class').value
        self.goal_offset = float(self.get_parameter('goal_offset').value)

        # TF
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # Subscriber
        self.create_subscription(
            Objects3DInfo,
            '/semantic_object_memory/objects',
            self.objects_callback,
            10
        )

        # Nav2 client
        self.nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')

        # State (🔥 key fix)
        self.goal_active = False
        self.goal_done = False
        self.last_target = None

        self.get_logger().info(f"Target class: {self.target_class}")

    # ===============================
    # TF: robot position
    # ===============================
    def get_robot_position(self):
        try:
            t = self.tf_buffer.lookup_transform(
                "map",
                "base_link",
                rclpy.time.Time()
            )
            return (
                t.transform.translation.x,
                t.transform.translation.y
            )
        except Exception:
            return None

    # ===============================
    # Main callback
    # ===============================
    def objects_callback(self, msg):

        if not msg.objects:
            return

        # Find target
        target = next(
            (o for o in msg.objects if o.class_name == self.target_class),
            None
        )

        if target is None:
            return

        x = target.position.x
        y = target.position.y

        # 🔒 If goal already completed → ignore
        if self.goal_done:
            # Only unlock if object moved far
            if self.last_target is not None:
                dx = x - self.last_target[0]
                dy = y - self.last_target[1]
                moved = math.sqrt(dx**2 + dy**2)

                if moved < 0.7:   # strong threshold
                    return
                else:
                    self.get_logger().info("Target moved → new goal allowed")
                    self.goal_done = False

        # 🚫 If currently navigating → ignore
        if self.goal_active:
            return

        # Send goal
        self.send_goal(x, y, msg.header.frame_id)

    # ===============================
    # Send goal
    # ===============================
    def send_goal(self, x, y, frame_id):

        robot_pos = self.get_robot_position()
        if robot_pos is None:
            return

        rx, ry = robot_pos

        dx = x - rx
        dy = y - ry
        dist = math.sqrt(dx**2 + dy**2)

        # Stop before object
        if dist > 0.01:
            scale = (dist - self.goal_offset) / dist
            x = rx + dx * scale
            y = ry + dy * scale

        self.get_logger().info(f"Sending goal → ({x:.2f}, {y:.2f})")

        goal_msg = NavigateToPose.Goal()

        pose = PoseStamped()
        pose.header.frame_id = frame_id
        pose.header.stamp = self.get_clock().now().to_msg()

        pose.pose.position.x = x
        pose.pose.position.y = y
        pose.pose.orientation.w = 1.0

        goal_msg.pose = pose

        self.nav_client.wait_for_server()

        self.goal_active = True
        self.goal_done = False
        self.last_target = (x, y)

        future = self.nav_client.send_goal_async(goal_msg)
        future.add_done_callback(self.goal_response_callback)

    # ===============================
    # Goal response
    # ===============================
    def goal_response_callback(self, future):
        goal_handle = future.result()

        if not goal_handle.accepted:
            self.get_logger().info("Goal rejected")
            self.goal_active = False
            return

        self.get_logger().info("Goal accepted")

        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self.get_result_callback)

    # ===============================
    # 🔥 NAV2 RESULT CONTROLS LOOP
    # ===============================
    def get_result_callback(self, future):

        result = future.result().result

        self.get_logger().info("Navigation finished (Nav2 result)")

        # 🔥 This is the key fix
        self.goal_active = False
        self.goal_done = True   # 🔒 lock system


def main():
    rclpy.init()
    node = Nav2ObjectGoal()

    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()