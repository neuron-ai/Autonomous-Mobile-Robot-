"""Automus RTAB-Map mapping using external EKF odometry."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from pathlib import Path
from datetime import datetime


def launch_rtabmap(context):
    database = Path(LaunchConfiguration("database_path").perform(context)).expanduser().resolve()
    if database.exists():
        raise RuntimeError(f"Mapping database already exists; choose a new path: {database}")
    if not database.parent.is_dir():
        raise RuntimeError(f"Database directory does not exist: {database.parent}")

    arguments = {
        "rgb_topic": "/camera/camera/color/image_raw",
        "depth_topic": "/camera/camera/aligned_depth_to_color/image_raw",
        "camera_info_topic": "/camera/camera/color/camera_info",
        "frame_id": "base_link",
        "map_frame_id": "map",
        "subscribe_scan": "true",
        "scan_topic": "/scan",
        "odom_topic": "/odom",
        "visual_odometry": "false",
        "icp_odometry": "false",
        "publish_tf_odom": "false",
        "publish_tf_map": "true",
        "approx_sync": "true",
        "sync_queue_size": "30",
        "topic_queue_size": "30",
        "wait_for_transform": "0.5",
        "qos": "2",
        "use_sim_time": "false",
        "rtabmap_viz": "false",
        "rviz": "false",
        "localization": "false",
        "database_path": str(database),
    }
    return [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare("rtabmap_launch"), "launch", "rtabmap.launch.py"
        ])),
        launch_arguments=arguments.items(),
    )]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "database_path",
            default_value=datetime.now().strftime("/tmp/automus_slam_%Y%m%d_%H%M%S.db"),
            description="Path to a new mapping database.",
        ),
        OpaqueFunction(function=launch_rtabmap),
    ])
