import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, GroupAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import SetRemap
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():

    rtabmap_launch_dir = os.path.join(
        get_package_share_directory('rtabmap_launch'), 'launch')

    rtabmap = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(rtabmap_launch_dir, 'rtabmap.launch.py')
        ),
        launch_arguments={

            # -----------------------------
            # CAMERA TOPICS (CONFIRMED)
            # -----------------------------
            'rgb_topic': '/camera/camera/color/image_raw',
            'depth_topic': '/camera/camera/aligned_depth_to_color/image_raw',
            'camera_info_topic': '/camera/camera/color/camera_info',

            # -----------------------------
            # FRAMES & ODOM
            # -----------------------------
            'frame_id': 'base_link',
            'odom_topic': '/odom',

            # -----------------------------
            # LIDAR
            # -----------------------------
            'subscribe_scan': 'true',
            'scan_topic': '/scan',

            # -----------------------------
            # MODE
            # -----------------------------
            'localization': 'true',
            'database_path': '/home/orin/.ros/rtabmap.db',

            # -----------------------------
            # SYNC (🔥 IMPORTANT FIX)
            # -----------------------------
            'approx_sync': 'true',
            'queue_size': '50',
            'approx_sync_max_interval': '0.01',

            # -----------------------------
            # OUTPUT
            # -----------------------------
            'publish_tf': 'true',
            'rtabmap_viz': 'true',

            # -----------------------------
            # MEMORY / LOCALIZATION
            # -----------------------------
            'Mem/InitWMWithAllNodes': 'true',
            'RGBD/OptimizeFromGraphEnd': 'true',

            # -----------------------------
            # 🔥 CRITICAL FIXES FOR YOUR ERROR
            # -----------------------------

            # Make odometry more robust (avoid 0 inliers issue)
            'Odom/Strategy': '0',  # Frame-to-frame (more stable)

            # Relax matching constraints
            'Vis/MinInliers': '10',
            'Vis/InlierDistance': '0.1',

            # Depth filtering (VERY IMPORTANT for D435i)
            'Vis/MinDepth': '0.3',
            'Vis/MaxDepth': '3.5',

            # Feature extraction robustness
            'Vis/MaxFeatures': '1000',

        }.items()
    )

    launch_group = GroupAction(
        actions=[
            SetRemap(src='/rtabmap/initialpose', dst='/initialpose'),
            rtabmap
        ]
    )

    return LaunchDescription([
        launch_group
    ])