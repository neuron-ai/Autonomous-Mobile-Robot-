from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(package='restaurant_task_manager', executable='task_manager',
             output='screen', parameters=[{'table_numbers': [1, 2, 3]}]),
    ])
