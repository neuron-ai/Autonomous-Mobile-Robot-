from ament_index_python.packages import get_package_share_directory
import os
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    pkg_path = get_package_share_directory('robot_tweaks')
    config_file = os.path.join(pkg_path, 'config', 'yolo.yaml')

    return LaunchDescription([

        Node(
            package='robot_perception',
            executable='yolo_node',
            name='yolo_node',
            parameters=[config_file],
            output='screen'
        ),

        Node(
            package='robot_perception',
            executable='yolo_depth_node',
            name='yolo_depth_node',
            parameters=[config_file],
            output='screen'
        ),

        Node(
            package='robot_perception',
            executable='semantic_object_memory',
            name='semantic_object_memory',
            parameters=[config_file],
            output='screen'
        ),
    ])