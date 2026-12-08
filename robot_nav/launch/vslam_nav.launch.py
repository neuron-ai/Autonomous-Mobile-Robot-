"""Run the protected Nav2 stack with an external RTAB-Map map and TF."""

from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    use_sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    tweaks_share = Path(get_package_share_directory('robot_tweaks'))
    params_file = str(tweaks_share / 'params' / 'nav2_param.yaml')

    actions = [
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('map_id', default_value=''),
    ]
    lifecycle_names = []

    def add_server(package, name, *, remappings=None, overrides=None):
        actions.append(Node(
            package=package,
            executable=name,
            name=name,
            parameters=[params_file, {'use_sim_time': use_sim_time, **(overrides or {})}],
            remappings=remappings,
        ))
        lifecycle_names.append(name)

    # Configure the controller first so its footprint is available to collision monitoring.
    add_server('nav2_planner', 'planner_server')
    velocity_output = [('cmd_vel', '/cmd_vel_nav')]
    add_server('nav2_controller', 'controller_server', remappings=velocity_output)
    add_server('nav2_smoother', 'smoother_server')
    add_server('nav2_behaviors', 'behavior_server', remappings=velocity_output)
    # add_server('nav2_velocity_smoother', 'velocity_smoother', remappings=[
    #     ('cmd_vel', '/cmd_vel_navgation'),
    #     ('cmd_vel_smoothed', '/cmd_vel_smoothed'),
    # ])
    add_server('nav2_collision_monitor', 'collision_monitor')

    add_server('nav2_bt_navigator', 'bt_navigator', remappings=[
        ('navigate_to_pose', '/navigate_to_pose'),
        ('navigate_through_poses', '/navigate_through_poses'),
    ], overrides={
        'default_nav_to_pose_bt_xml': str(tweaks_share / 'config' / 'nav2pose_w_rep_rec.xml'),
    })

    actions.extend([
        # Node(
        #     package='robot_navigation_manager',
        #     executable='motion_supervisor',
        # ),
        # Node(
        #     package='robot_navigation_manager',
        #     executable='navigation_manager',
        #     parameters=[{
        #         'map_id': ParameterValue(LaunchConfiguration('map_id'), value_type=str),
        #         'use_sim_time': use_sim_time,
        #     }],
        # ),
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_navigation',
            parameters=[{
                'use_sim_time': use_sim_time,
                'autostart': True,
                'node_names': lifecycle_names,
            }],
        ),
    ])
    return LaunchDescription(actions)
