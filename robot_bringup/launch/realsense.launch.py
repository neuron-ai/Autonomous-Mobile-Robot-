from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():

    return LaunchDescription([

        Node(
            package='realsense2_camera',
            executable='realsense2_camera_node',
            name='camera',
            namespace='camera',
            output='screen',

            parameters=[{

                # Streams
                'enable_color': True,
                'enable_depth': True,
                'align_depth.enable': True,
                'enable_sync': True,

                # 🔥 ULTRA LOW SETTINGS
                'depth_module.width': 320,
                'depth_module.height': 240,
                'depth_module.fps': 10,

                'rgb_camera.width': 320,
                'rgb_camera.height': 240,
                'rgb_camera.fps': 10,

                # 🔥 TURN OFF EVERYTHING EXTRA
                'enable_infra1': False,
                'enable_infra2': False,
                'enable_gyro': False,
                'enable_accel': False,
                'pointcloud.enable': False,

                # 🔥 CRITICAL PERFORMANCE FLAGS
                'enable_colorizer': False,
                'enable_depth_to_color': False,
                'enable_hdr': False,

                # reduce USB load
                'usb_port_id': '2-1.4',

                # reduce processing
                'publish_tf': False
            }]
        )
    ])