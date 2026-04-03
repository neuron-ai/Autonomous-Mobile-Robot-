import os
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    pkg_share = "/ssd/robot_ws/src/robot_firmware/config"
    ekf_config_path = os.path.join(pkg_share, 'ekf.yaml')
    
    lidar_launch = os.path.join(
        get_package_share_directory('sllidar_ros2'),
        'launch',
        'sllidar_c1_launch.py'
    )

    realsense_launch = os.path.join(
        get_package_share_directory('realsense2_camera'),
        'launch',
        'rs_launch.py'
    )

    # -------------------------
    # Static TF Nodes
    # -------------------------
    base_to_link_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='base_footprint_to_base_link',
        arguments=['0', '0', '0', '0', '0', '0', 'base_footprint', 'base_link']
    )

    laser_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='base_link_to_laser',
        arguments=['0', '0', '0.18', '0', '0', '0', 'base_link', 'laser']
    )

    imu_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='base_link_to_imu',
        arguments=['0', '0', '0.09', '0', '0', '0', 'base_link', 'imu_link']
    )

    camera_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='base_link_to_camera',
        arguments=['0.10', '0', '0.165', '0', '0', '0', 'base_link', 'camera_link']
    )

    # -------------------------
    # Launch Description
    # -------------------------
    return LaunchDescription([
        base_to_link_tf,
        laser_tf,
        imu_tf,
        camera_tf,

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

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(realsense_launch),
            launch_arguments={
                'depth_module.depth_profile': '640x480x15',
                'rgb_camera.color_profile': '640x480x15',
                'enable_sync': 'true',
                'align_depth.enable': 'true',
                'pointcloud.enable': 'false'
            }.items()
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
                arguments=['--ros-args', '--log-level', 'error'],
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