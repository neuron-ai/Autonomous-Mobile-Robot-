"""Automus RTAB-Map localization using external EKF odometry."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from pathlib import Path
import sqlite3


def launch_rtabmap(context):
    database = Path(LaunchConfiguration("database_path").perform(context)).expanduser().resolve()
    if not database.is_file() or database.stat().st_size == 0:
        raise RuntimeError(f"Localization database missing or empty: {database}")
    # Reject initialized SQLite files that contain no RTAB-Map nodes, too.
    try:
        with sqlite3.connect(database.as_uri() + "?mode=ro", uri=True) as connection:
            if connection.execute("SELECT 1 FROM Node LIMIT 1").fetchone() is None:
                raise RuntimeError(f"Localization database has no map nodes: {database}")
    except sqlite3.Error as exc:
        raise RuntimeError(f"Cannot read RTAB-Map database {database}: {exc}") from exc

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
        "localization": "true",
        "database_path": str(database),
        "args": "--Grid/Sensor 0",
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
            description="Path to a saved RTAB-Map database (use a test copy).",
        ),
        OpaqueFunction(function=launch_rtabmap),
    ])
