#!/usr/bin/env python3

import math
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from interfaces.srv import GetObjectByQuery
import tf2_ros
from tf2_ros import TransformException

class Nav2ObjectQueryGoal(Node):
    def __init__(self):
        super().__init__(
            'nav2_object_query_goal'
        )
        self.declare_parameter(
            'object_query_topic',
            '/object_query'
        )
        self.declare_parameter(
            'goal_offset',
            0.5
        )
        self.query_topic = (
            self.get_parameter(
                'object_query_topic'
            ).value
        )
        self.goal_offset = float(
            self.get_parameter(
                'goal_offset'
            ).value
        )
        self.query_client = self.create_client(
            GetObjectByQuery,
            '/vector_memory_node/query_object'
        )
        self.nav_client = ActionClient(
            self,
            NavigateToPose,
            '/navigate_to_pose'
        )
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(
            self.tf_buffer,
            self
        )
        self.query_sub = self.create_subscription(
            __import__(
                'std_msgs.msg',
                fromlist=['String']
            ).String,
            self.query_topic,
            self.query_callback,
            10
        )
        self.get_logger().info(
            f'listening for object queries on '
            f'{self.query_topic}'
        )

    def query_callback(self, msg):
        query = msg.data.strip()
        if not query:
            self.get_logger().warn(
                'empty object query'
            )
            return
        self.get_logger().info(
            f'[query] received: "{query}"'
        )
        if not self.query_client.wait_for_service(
            timeout_sec=2.0
        ):
            self.get_logger().error(
                'vector memory service is not available'
            )
            return
        request = GetObjectByQuery.Request()
        request.query = query
        request.min_similarity = 0.20
        future = self.query_client.call_async(
            request
        )
        future.add_done_callback(
            self.query_response_callback
        )

    def query_response_callback(self, future):
        try:
            result = future.result()
        except Exception as exc:
            self.get_logger().error(
                f'memory query failed: {exc}'
            )
            return
        if not result.success:
            self.get_logger().warn(
                f'memory query failed: '
                f'{result.message} '
                f'(similarity={result.similarity:.3f})'
            )
            return
        obj = result.object
        object_x = float(
            obj.position.x
        )
        object_y = float(
            obj.position.y
        )
        object_z = float(
            obj.position.z
        )
        self.get_logger().info(
            f'[memory] found {obj.class_name} '
            f'at map '
            f'({object_x:.3f}, '
            f'{object_y:.3f}, '
            f'{object_z:.3f}) '
            f'similarity={result.similarity:.3f}'
        )
        self.navigate_to_object(
            object_x,
            object_y
        )

    def navigate_to_object(
        self,
        object_x,
        object_y
    ):
        try:
            transform = self.tf_buffer.lookup_transform(
                'map',
                'base_link',
                rclpy.time.Time(),
                timeout=rclpy.duration.Duration(
                    seconds=2.0
                )
            )
        except TransformException as exc:
            self.get_logger().error(
                f'cannot get map -> base_link: {exc}'
            )
            return
        robot_x = float(
            transform.transform.translation.x
        )
        robot_y = float(
            transform.transform.translation.y
        )
        dx = object_x - robot_x
        dy = object_y - robot_y
        distance = math.hypot(
            dx,
            dy
        )
        self.get_logger().info(
            f'[nav] robot = '
            f'({robot_x:.3f}, {robot_y:.3f})'
        )
        self.get_logger().info(
            f'[nav] object = '
            f'({object_x:.3f}, {object_y:.3f})'
        )
        self.get_logger().info(
            f'[nav] distance = '
            f'{distance:.3f} m'
        )
        if distance <= self.goal_offset:
            self.get_logger().info(
                'robot is already within '
                'the object approach distance'
            )
            return
        ux = dx / distance
        uy = dy / distance
        goal_x = (
            object_x
            - self.goal_offset * ux
        )
        goal_y = (
            object_y
            - self.goal_offset * uy
        )
        yaw = math.atan2(
            object_y - goal_y,
            object_x - goal_x
        )
        qz = math.sin(
            yaw / 2.0
        )
        qw = math.cos(
            yaw / 2.0
        )
        self.get_logger().info(
            f'[nav] goal = '
            f'({goal_x:.3f}, {goal_y:.3f})'
        )
        self.get_logger().info(
            f'[nav] yaw = '
            f'{yaw:.3f} rad '
            f'({math.degrees(yaw):.1f} deg)'
        )
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = (
            self.get_clock().now().to_msg()
        )
        goal.pose.pose.position.x = goal_x
        goal.pose.pose.position.y = goal_y
        goal.pose.pose.position.z = 0.0
        goal.pose.pose.orientation.x = 0.0
        goal.pose.pose.orientation.y = 0.0
        goal.pose.pose.orientation.z = qz
        goal.pose.pose.orientation.w = qw
        if not self.nav_client.wait_for_server(
            timeout_sec=5.0
        ):
            self.get_logger().error(
                'Nav2 /navigate_to_pose '
                'action server is not available'
            )
            return
        self.get_logger().info(
            '[nav] sending remembered-object goal'
        )
        future = self.nav_client.send_goal_async(
            goal
        )
        future.add_done_callback(
            self.goal_response_callback
        )
        
    def goal_response_callback(
        self,
        future
    ):
        try:
            goal_handle = future.result()
        except Exception as exc:
            self.get_logger().error(
                f'failed to send Nav2 goal: {exc}'
            )
            return
        if not goal_handle.accepted:
            self.get_logger().error(
                'Nav2 rejected the remembered-object goal'
            )
            return
        self.get_logger().info(
            '[nav] remembered-object goal accepted'
        )
        result_future = (
            goal_handle.get_result_async()
        )
        result_future.add_done_callback(
            self.navigation_result_callback
        )

    def navigation_result_callback(
        self,
        future
    ):
        try:
            result = future.result()
        except Exception as exc:
            self.get_logger().error(
                f'Nav2 result error: {exc}'
            )
            return
        status = result.status
        self.get_logger().info(
            f'[nav] navigation finished '
            f'with status {status}'
        )

def main(args=None):
    rclpy.init(args=args)
    node = Nav2ObjectQueryGoal()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()

if __name__ == '__main__':
    main()