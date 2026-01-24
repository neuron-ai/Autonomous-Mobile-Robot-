import os
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():

    robot_hardware = get_package_share_directory('robot_bringup')
    robot_nav = get_package_share_directory('robot_nav')

    hardware_launch = os.path.join(
        robot_hardware,
        'launch',
        'hardware_bringup.launch.py'
    )

    nav2_launch = os.path.join(
        robot_nav,
        'launch',
        'navigation.launch.py'
    )

    return LaunchDescription([
        
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(hardware_launch)
        ),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(nav2_launch)
        ),
    ])
