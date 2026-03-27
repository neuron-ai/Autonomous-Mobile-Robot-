from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():

    return LaunchDescription([

        Node(
            package='rtabmap_odom',
            executable='rgbd_odometry',
            name='rgbd_odometry',
            output='screen',

            parameters=[{
                'frame_id': 'base_link',
                'odom_frame_id': 'odom',

                'subscribe_depth': True,
                'subscribe_rgb': True,

                'approx_sync': True,

                # performance tuning
                'queue_size': 30,
                'publish_tf': True
            }],

            remappings=[
                ('rgb/image', '/camera/camera/color/image_raw'),
                ('depth/image', '/camera/camera/aligned_depth_to_color/image_raw'),
                ('rgb/camera_info', '/camera/camera/color/camera_info')
            ]
        ),
-
        Node(
            package='rtabmap_slam',
            executable='rtabmap',
            name='rtabmap',
            output='screen',

            parameters=[{
                'frame_id': 'base_link',
                'odom_frame_id': 'odom',

                'subscribe_depth': True,
                'subscribe_rgb': True,
                'subscribe_scan': True,

                'approx_sync': True,

                'RGBD/LinearUpdate': 0.05,
                'RGBD/AngularUpdate': 0.05,
                'Mem/NotLinkedNodesKept': False,
                'Mem/STMSize': 30,

                # Use lidar + vision
                'Reg/Strategy': 1,
                'Grid/FromDepth': True,
                'Grid/RangeMax': 5.0
            }],

            remappings=[
                ('rgb/image', '/camera/camera/color/image_raw'),
                ('depth/image', '/camera/camera/aligned_depth_to_color/image_raw'),
                ('rgb/camera_info', '/camera/camera/color/camera_info'),
                ('scan', '/scan')
            ]
        ),

        """Node(
            package='rtabmap_viz',
            executable='rtabmap_viz',
            name='rtabmap_viz',
            output='screen',

            parameters=[{
                'frame_id': 'base_link',
                'subscribe_depth': True,
                'subscribe_rgb': True,
                'subscribe_scan': True,
                'approx_sync': True
            }],

            remappings=[
                ('rgb/image', '/camera/camera/color/image_raw'),
                ('depth/image', '/camera/camera/aligned_depth_to_color/image_raw'),
                ('rgb/camera_info', '/camera/camera/color/camera_info'),
                ('scan', '/scan')
            ]
        )"""
    ])