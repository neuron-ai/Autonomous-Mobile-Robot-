import os
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    pkg_config = "/ssd/robot_ws/src/robot_tweaks/config"
    pkg_params = "/ssd/robot_ws/src/robot_tweaks/params"

    ekf_config_path = os.path.join(pkg_config, 'ekf.yaml')
    motor_params_path = os.path.join(pkg_params, 'motor_params.yaml')

    lidar_launch = os.path.join(
        get_package_share_directory('rplidar_ros'),
        'launch',
        'rplidar_c1_launch.py'
    )

    realsense_launch = os.path.join(
        get_package_share_directory('realsense2_camera'),
        'launch',
        'rs_launch.py'
    )

    return LaunchDescription([

        # ================= TF =================
        Node(
            package='robot_description',
            executable='static_sensor_tf',
            name='static_tf',
            output='screen'
        ),

        # ================= DIFF DRIVE =================
        Node(
            package='robot_firmware',
            executable='diff_drive_node',
            name='diff_drive',
            output='screen',
            parameters=[motor_params_path]   
        ),

        # ================= IMU =================
        Node(
            package='robot_firmware',
            executable='imu_node',
            name='imu',
            output='screen'
        ),

        # ================= LIDAR =================
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(lidar_launch),   
            launch_arguments={
                'serial_port': '/dev/LIDAR',
            }.items()
        ),

        # ================= REALSENSE =================
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(realsense_launch),
            launch_arguments={
                'depth_module.depth_profile':  '640x480x15',
                'rgb_camera.color_profile':    '640x480x15',
                'enable_sync':                 'true',
                'align_depth.enable':          'true',
                'pointcloud.enable':           'true',         # ← filter dot notation
                'pointcloud.stream_filter':    '2',            # ← color texture
                'pointcloud.allow_no_texture_points': 'true',  # ← NEW: full depth coverage
            }.items()
        ),

        # ================= EKF =================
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