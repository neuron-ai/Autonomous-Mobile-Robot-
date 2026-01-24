import os
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    pkg_share = "/home/rpi/robot_ws/src/robot_firmware/config"
    ekf_config_path = os.path.join(pkg_share, 'ekf.yaml')
    lidar_launch = os.path.join(
        get_package_share_directory('sllidar_ros2'),
        'launch',
        'sllidar_c1_launch.py'
    )

    return LaunchDescription([
        Node(
            package='robot_description',
            executable='static_sensor_tf',
            name='static_sensor_tf',
            output='screen'
        ),

        Node(
            package='robot_firmware',
            executable='diff_drive_node',
            name='diff_drive',
            output='screen'
        ),

        Node(
            package='robot_firmware',
            executable='imu_node',
            name='imu',
            output='screen'
        ),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(lidar_launch)
        ),

        Node(
            package='rf2o_laser_odometry',
            executable='rf2o_laser_odometry_node',
            name='rf2o_laser_odometry',
            output='screen',
            parameters=[{
                'laser_scan_topic' : '/scan',
                'odom_topic' : '/odom_lbo',
                'publish_tf' : False,
                'base_frame_id' : 'base_link',
                'odom_frame_id' : 'odom',
                'init_pose_from_topic' : '',
                'freq' : 10.0}],
            arguments=['--ros-args', '--log-level', 'error']
        ),
        
        Node(
            package='robot_localization',
            executable='ekf_node',
            name='ekf_filter_node',
            output='screen',
            parameters=[ekf_config_path, {'use_sim_time': False}],
            remappings=[
                ('/odometry/filtered', '/odom')
            ],
        )
    ])
