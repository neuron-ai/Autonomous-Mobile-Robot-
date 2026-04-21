import os
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, GroupAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import PushRosNamespace, SetRemap
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    rtabmap_launch_dir = os.path.join(
        get_package_share_directory('rtabmap_launch'), 'launch')

    # Define the inclusion of the base rtabmap launch
    rtabmap_vslam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(rtabmap_launch_dir, 'rtabmap.launch.py')
        ),
        launch_arguments={
            'rgb_topic': '/camera/camera/color/image_raw',
            'depth_topic': '/camera/camera/aligned_depth_to_color/image_raw',
            'camera_info_topic': '/camera/camera/color/camera_info',
            'frame_id': 'base_link',
            'odom_topic': '/odom',
            'subscribe_scan': 'true',
            'scan_topic': '/scan',
            'localization': 'true',
            'database_path': '/home/orin/.ros/rtabmap.db',
            'approx_sync': 'true',
            'qos': '1',
            'publish_tf': 'true',
            'rtabmap_viz': 'false',
            'Mem/InitWMWithAllNodes': 'true',
            'RGBD/OptimizeFromGraphEnd': 'true',
        }.items()
    )

    # Wrap it in a GroupAction to apply remappings correctly
    rtabmap_with_remappings = GroupAction(
        actions=[
            #SetRemap(src='/rtabmap/map', dst='/map'),
            SetRemap(src='/rtabmap/initialpose', dst='/initialpose'),
            rtabmap_vslam,
        ]
    )

    return LaunchDescription([
        rtabmap_with_remappings
    ])