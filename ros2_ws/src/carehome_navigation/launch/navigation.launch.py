"""Gazebo care home + fresh SLAM + Nav2 (no AMCL, no map server).

SLAM Toolbox owns map -> odom; Nav2 plans in the live sensor-built map.
The collision monitor is the last stage before /cmd_vel.
"""
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

NAV2_NODES = [
    # (package, executable, remappings)
    ('nav2_controller', 'controller_server', [('cmd_vel', 'cmd_vel_nav')]),
    ('nav2_planner', 'planner_server', []),
    ('nav2_behaviors', 'behavior_server', [('cmd_vel', 'cmd_vel_nav')]),
    ('nav2_velocity_smoother', 'velocity_smoother', [('cmd_vel', 'cmd_vel_nav')]),
    ('nav2_collision_monitor', 'collision_monitor', []),
    ('nav2_bt_navigator', 'bt_navigator', []),
]


def generate_launch_description():
    sim_share = Path(get_package_share_directory('carehome_simulation'))
    nav_share = Path(get_package_share_directory('carehome_navigation'))
    params = LaunchConfiguration('params_file')
    nav2 = [
        Node(package=package, executable=executable, name=executable, output='screen',
             parameters=[params, {'use_sim_time': True}], remappings=remaps,
             respawn=False)
        for package, executable, remaps in NAV2_NODES
    ]
    nav2.append(Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                     name='lifecycle_manager_navigation', output='screen',
                     parameters=[params, {'use_sim_time': True}]))
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='care_home',
                              choices=['care_home', 'care_home_blocked']),
        DeclareLaunchArgument('gui', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('params_file', default_value=str(nav_share / 'config/nav2_params.yaml')),
        DeclareLaunchArgument('nav2_delay_s', default_value='8.0',
                              description='Wall seconds before Nav2 starts, so SLAM has a first map'),
        # Scoped so the included rviz:=false does not leak into this launch's own rviz flag.
        GroupAction(scoped=True, actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(sim_share / 'launch/mapping.launch.py')),
            launch_arguments={'world': LaunchConfiguration('world'),
                              'gui': LaunchConfiguration('gui'),
                              'rviz': 'false'}.items())]),
        Node(package='rviz2', executable='rviz2', name='rviz2', output='screen',
             arguments=['-d', str(nav_share / 'config/navigation.rviz')],
             parameters=[{'use_sim_time': True}],
             condition=IfCondition(LaunchConfiguration('rviz'))),
        TimerAction(period=LaunchConfiguration('nav2_delay_s'), actions=nav2),
    ])
