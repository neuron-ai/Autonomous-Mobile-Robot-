import os
from launch import LaunchDescription
from launch_ros.actions import Node, SetRemap
from launch.actions import GroupAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    pkg_config = "/ssd/robot_ws/src/robot_tweaks/config"
    pkg_params = "/ssd/robot_ws/src/robot_tweaks/params"

    ekf_config_path = os.path.join(pkg_config, 'ekf.yaml')
    motor_params_path = os.path.join(pkg_params, 'motor_params.yaml')
    lidar_params_path = os.path.join(pkg_params, 'lidar_filters.yaml')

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
        GroupAction(scoped=True, actions=[
            SetRemap(
                    src='/scan',
                    dst='/scan_raw'
                ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(lidar_launch),
                launch_arguments={'serial_port': '/dev/LIDAR'}.items(),
            ),
        ]),

        # ================= LIDAR SELF-FILTER =================

        Node(
            package='laser_filters',
            executable='scan_to_scan_filter_chain',
            name='scan_to_scan_filter_chain',
            output='screen',

            parameters=[
                lidar_params_path
            ],

            remappings=[
                ('scan', '/scan_raw'),
                ('scan_filtered', '/scan'),
            ]),

        # ================= REALSENSE =================
        GroupAction(scoped=True, actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(realsense_launch),
                launch_arguments={
                    'enable_depth': 'true',
                    'depth_module.depth_profile': '640x480x15',
                    'enable_color': 'true',
                    'rgb_camera.color_profile': '640x480x15',
                    'align_depth.enable': 'true',
                    'enable_gyro': 'false',
                    'enable_accel': 'false',
                }.items(),
            ),
        ]),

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