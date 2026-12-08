import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from .state_machine import StateMachine


class TaskManager(Node):
    def __init__(self):
        super().__init__('restaurant_task_manager')
        self.declare_parameter('table_numbers', [1, 2, 3])
        self.fsm = StateMachine(self.get_parameter('table_numbers').value)
        # Isolated namespace for Phase 1: no physical navigation requests.
        self.goal_pub = self.create_publisher(String, '/restaurant_test/nav_goal', 10)
        self.status_pub = self.create_publisher(String, '/restaurant_test/status', 10)
        self.subs = [
            self.create_subscription(String, '/restaurant/app_cmd', self.app_callback, 10),
            self.create_subscription(String, '/restaurant/voice_cmd', self.voice_callback, 10),
            self.create_subscription(String, '/restaurant_test/nav_result', self.nav_callback, 10),
        ]
        self.create_timer(1.0, self.publish_status)
        self.get_logger().warning('test navigation topics only')

    def app_callback(self, msg):
        self.process_command('APP', msg.data)

    def voice_callback(self, msg):
        self.process_command('VOICE', msg.data)

    def process_command(self, source, command):
        accepted, goal = self.fsm.command(source, command)
        if not accepted:
            self.get_logger().info(f'Ignored {source}: {command} in {self.fsm.state}')
            return
        self.get_logger().info(f'Accepted {source}: {command} -> {self.fsm.state}')
        self.publish_status()
        if goal:
            self.goal_pub.publish(String(data=goal))
            self.get_logger().info(f'Test goal: {goal}')

    def nav_callback(self, msg):
        if self.fsm.navigation_result(msg.data):
            self.get_logger().info(f'Navigation result -> {self.fsm.state}')
            self.publish_status()
        else:
            self.get_logger().warning(f'Ignored navigation result: {msg.data}')

    def publish_status(self):
        self.status_pub.publish(String(data=self.fsm.state))


def main(args=None):
    rclpy.init(args=args)
    node = TaskManager()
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
