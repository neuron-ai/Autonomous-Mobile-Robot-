#!/usr/bin/env python3
import math
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.time import Time
from std_msgs.msg import String
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from action_msgs.msg import GoalStatus
from interfaces.srv import GetObjectByQuery
from tf2_ros import Buffer, TransformListener, TransformException


class Nav2ObjectQueryGoal(Node):
    def __init__(self):
        super().__init__('nav2_object_query_goal')
        for name, value in [('object_query_topic', '/object_query'),
                            ('goal_offset', 1.0),
                            ('nav_action_name', '/navigate_to_pose'),
                            ('execute', False)]:
            self.declare_parameter(name, value)
        self.offset = float(self.get_parameter('goal_offset').value)
        if not math.isfinite(self.offset) or self.offset <= 0:
            raise ValueError('goal_offset must be positive and finite')
        self.execute = self.get_parameter('execute').value
        self.memory = self.create_client(GetObjectByQuery, '/vector_memory_node/query_object')
        self.nav = ActionClient(self, NavigateToPose, self.get_parameter('nav_action_name').value)
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.results = self.create_publisher(String, '/restaurant_test/nav_result', 10)
        self.create_subscription(String, '/restaurant_test/nav_goal', self.task_callback, 10)
        self.create_subscription(String, self.get_parameter('object_query_topic').value, self.query_callback, 10)
        self.busy = False
        self.request = None
        self.completed = {}
        self.nav_goal_handle = None
        self.get_logger().warning(f'TEMPORARY TEST: kitchen/home simulated; physical navigation enabled={self.execute}')

    def reply(self, request, status):
        if request is not None:
            rid, destination = request
            self.completed[rid] = (destination, status)
            self.results.publish(String(data=f'{rid} {destination} {status}'))
        self.get_logger().info(f'{request}: {status}')

    def finish(self, status):
        self.reply(self.request, status)
        self.request = None
        self.nav_goal_handle = None
        self.busy = False

    def task_callback(self, msg):
        parts = msg.data.split()
        if len(parts) != 2:
            self.get_logger().warning('Invalid task navigation request')
            return
        rid, destination = parts
        request = (rid, destination)
        if rid in self.completed:
            old_destination, status = self.completed[rid]
            if old_destination == destination:
                self.reply(request, status)
            return
        if self.busy:
            if request != self.request:
                self.reply(request, 'FAILURE')
            return
        if destination in ('KITCHEN', 'HOME_DOCK'):
            self.get_logger().warning(f'SIMULATED arrival: {destination}; no movement')
            self.reply(request, 'SUCCESS')
        elif destination == 'TABLE_1':
            self.start_query('bottle', request)
        else:
            self.reply(request, 'FAILURE')

    def query_callback(self, msg):
        if msg.data.strip() and not self.busy:
            self.start_query(msg.data.strip(), None)

    def start_query(self, query, request):
        self.busy = True
        self.request = request
        self.query = query
        if not self.memory.service_is_ready():
            self.get_logger().error('Memory service unavailable')
            self.finish('FAILURE')
            return
        req = GetObjectByQuery.Request()
        req.query = query
        req.min_similarity = 0.20
        self.memory.call_async(req).add_done_callback(self.memory_result)

    def memory_result(self, future):
        try:
            result = future.result()
            if not result.success:
                raise RuntimeError(result.message)
            obj = result.object
            if self.request and obj.class_name.strip().lower() != 'bottle':
                raise RuntimeError('Memory did not return a bottle')
            x, y = float(obj.position.x), float(obj.position.y)
            tf = self.tf.lookup_transform('map', 'base_link', Time())
            rx, ry = tf.transform.translation.x, tf.transform.translation.y
            if not all(map(math.isfinite, (x, y, rx, ry))):
                raise ValueError('Invalid position')
            dx, dy = x-rx, y-ry
            distance = math.hypot(dx, dy)
            if distance <= self.offset:
                self.get_logger().info('Already within approach distance')
                self.finish('SUCCESS')
                return
            gx, gy = x-self.offset*dx/distance, y-self.offset*dy/distance
            yaw = math.atan2(dy, dx)
            self.get_logger().info(f'{obj.class_name}: goal=({gx:.3f}, {gy:.3f}), yaw={yaw:.3f}')
            if not self.execute:
                raise RuntimeError('Preview only: physical navigation disabled')
            if not self.nav.server_is_ready():
                raise RuntimeError('Nav2 action server unavailable')
            goal = NavigateToPose.Goal()
            goal.pose = PoseStamped()
            goal.pose.header.frame_id = 'map'
            goal.pose.header.stamp = self.get_clock().now().to_msg()
            goal.pose.pose.position.x = gx
            goal.pose.pose.position.y = gy
            goal.pose.pose.orientation.z = math.sin(yaw/2)
            goal.pose.pose.orientation.w = math.cos(yaw/2)
            self.nav.send_goal_async(goal).add_done_callback(self.goal_response)
        except Exception as exc:
            self.get_logger().error(str(exc))
            self.finish('FAILURE')

    def goal_response(self, future):
        try:
            self.nav_goal_handle = future.result()
            if not self.nav_goal_handle.accepted:
                raise RuntimeError('Nav2 rejected goal')
            self.nav_goal_handle.get_result_async().add_done_callback(self.nav_result)
        except Exception as exc:
            self.get_logger().error(str(exc))
            self.finish('FAILURE')

    def nav_result(self, future):
        try:
            status = future.result().status
            self.finish('SUCCESS' if status == GoalStatus.STATUS_SUCCEEDED else 'FAILURE')
        except Exception as exc:
            self.get_logger().error(str(exc))
            self.finish('FAILURE')


def main(args=None):
    rclpy.init(args=args)
    node = Nav2ObjectQueryGoal()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
