"""Gazebo care home + fresh SLAM + Nav2 (no AMCL, no map server).

SLAM Toolbox owns map -> odom; Nav2 plans in the live sensor-built map.
The collision monitor is the last stage before /cmd_vel.
"""
from pathlib import Path
import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, GroupAction, IncludeLaunchDescription,
                            OpaqueFunction, TimerAction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from carehome_navigation.robot_params import nav2_params_for
from carehome_simulation.robots import default_robot, robot_names, robot_profile

NAV2_NODES = [
    # (package, executable, remappings)
    ('nav2_controller', 'controller_server', [('cmd_vel', 'cmd_vel_nav')]),
    ('nav2_planner', 'planner_server', []),
    ('nav2_behaviors', 'behavior_server', [('cmd_vel', 'cmd_vel_nav')]),
    ('nav2_velocity_smoother', 'velocity_smoother', [('cmd_vel', 'cmd_vel_nav')]),
    ('nav2_collision_monitor', 'collision_monitor', []),
    ('nav2_bt_navigator', 'bt_navigator', []),
]


def delayed_nav2(context):
    """Nav2 servers, then the lifecycle manager, after fixed delays.

    Values are resolved here, at launch time. The timers fire seconds later; if
    they still referred to launch configurations, an including launch file that
    scopes this one (GroupAction scoped=True) would already have discarded them
    and Nav2 would never start ("launch configuration 'nav2_delay_s' does not
    exist").
    """
    params = LaunchConfiguration('params_file').perform(context)
    robot = LaunchConfiguration('robot', default=default_robot()).perform(context)
    if not params:
        # Shared settings plus the selected robot's own (config/robots/<robot>.yaml).
        share = Path(get_package_share_directory('carehome_navigation'))
        params = str(nav2_params_for(share / 'config', robot))
    nav2_delay = float(LaunchConfiguration('nav2_delay_s').perform(context))
    lifecycle_delay = float(LaunchConfiguration('lifecycle_delay_s').perform(context))
    allow_unknown = LaunchConfiguration('allow_unknown').perform(context).lower() == 'true'
    allow_topic_goals = LaunchConfiguration('allow_topic_goals').perform(context).lower() == 'true'
    # Optional NavigateToPose tree that looks at a fixture room's doorway before entering
    # (config/behavior_trees/doorway_look_first.xml). Off by default.
    look_first = LaunchConfiguration('doorway_look_first', default='false').perform(context).lower() == 'true'
    bt_override = ({'default_nav_to_pose_bt_xml': str(Path(get_package_share_directory('carehome_navigation'))
                                                     / 'config/behavior_trees/doorway_look_first.xml')}
                   if look_first else {})
    controller=yaml.safe_load(Path(params).read_text())['controller_server']['ros__parameters']
    # One exploration clearance for the authority, the Transition controller and the mission:
    # they refuse to work together unless the three values are identical.
    clearance = LaunchConfiguration('clearance_m', default='').perform(context)
    clearance = float(clearance) if clearance else float(robot_profile(robot)['exploration_clearance_m'])
    authority=Node(package='carehome_navigation', executable='exploration_path_check', output='screen',
                   parameters=[{'use_sim_time':True, 'clearance_m': clearance,
                     'tracking_allowance_m':float(LaunchConfiguration('tracking_allowance_m',default='0.1').perform(context)),
                     'start_transition_max_m':float(LaunchConfiguration('start_transition_max_m',default='0.5').perform(context)),
                     'goal_position_tolerance_m':float(controller['general_goal_checker']['xy_goal_tolerance'])}])
    servers = [
        Node(package=package, executable=executable, name=executable, output='screen',
             parameters=[params, {'use_sim_time': True},
                         {'GridBased.allow_unknown': allow_unknown} if executable == 'planner_server' else {},
                         {'Transition.clearance_m': clearance,
                          'Transition.tracking_allowance_m':float(LaunchConfiguration('tracking_allowance_m',default='0.1').perform(context)),
                          'Transition.start_transition_max_m':float(LaunchConfiguration('start_transition_max_m',default='0.5').perform(context)),
                          'Transition.stop_tolerance_m':float(controller['general_goal_checker']['xy_goal_tolerance'])}
                         if executable=='controller_server' else {},
                         bt_override if executable == 'bt_navigator' else {}],
             # Nav2 self-forwards goal_pose into an action, bypassing the owner.
             # Keep RViz's label topic separate when a manager owns navigation.
             remappings=remaps + ([('goal_pose', 'navigation/unmanaged_goal_pose')]
                                  if executable == 'bt_navigator' and not allow_topic_goals else []),
             respawn=False)
        for package, executable, remaps in NAV2_NODES
    ]
    # Nav2's lifecycle manager gives a node about 2 s to answer get_state and
    # aborts the whole bringup otherwise, which kept happening to bt_navigator in
    # the busy container. It therefore does not autostart (see nav2_params.yaml);
    # nav2_bringup starts it once every node is responsive.
    lifecycle_manager = Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                             name='lifecycle_manager_navigation', output='screen',
                             parameters=[params, {'use_sim_time': True}])
    # Waits until every managed node answers, then starts them (with retries).
    bringup = Node(package='carehome_navigation', executable='nav2_bringup', name='nav2_bringup',
                   output='screen', parameters=[{'use_sim_time': True, 'params_file': params}])
    return [TimerAction(period=nav2_delay, actions=servers),
            TimerAction(period=nav2_delay + lifecycle_delay, actions=[lifecycle_manager, bringup]),authority]


def generate_launch_description():
    sim_share = Path(get_package_share_directory('carehome_simulation'))
    nav_share = Path(get_package_share_directory('carehome_navigation'))
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='care_home',
                              choices=['care_home', 'care_home_blocked', 'care_home_all_blocked', 'care_home_people']),
        DeclareLaunchArgument('robot', default_value=default_robot(), choices=robot_names(),
                              description='Robot to simulate and to load Nav2 settings for'),
        DeclareLaunchArgument('gui', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('allow_unknown', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('allow_topic_goals', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('doorway_look_first', default_value='false', choices=['true', 'false'],
                              description='Look at a fixture room doorway from the corridor before entering'),
        DeclareLaunchArgument('clearance_m', default_value='',
                              description="Exploration safety disc radius; empty uses the robot's"),
        DeclareLaunchArgument('tracking_allowance_m', default_value='0.1'),
        DeclareLaunchArgument('start_transition_max_m', default_value='0.5'),
        DeclareLaunchArgument('params_file', default_value='',
                              description="Full Nav2 parameter file; empty uses the selected robot's"),
        DeclareLaunchArgument('nav2_delay_s', default_value='8.0',
                              description='Wall seconds before Nav2 starts, so SLAM has a first map'),
        DeclareLaunchArgument('lifecycle_delay_s', default_value='6.0',
                              description='Extra wall seconds before Nav2 lifecycle bringup'),
        # Scoped so the included rviz:=false does not leak into this launch's own rviz flag.
        GroupAction(scoped=True, actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(sim_share / 'launch/mapping.launch.py')),
            launch_arguments={'world': LaunchConfiguration('world'),
                              'robot': LaunchConfiguration('robot'),
                              'gui': LaunchConfiguration('gui'),
                              'rviz': 'false'}.items())]),
        Node(package='rviz2', executable='rviz2', name='rviz2', output='screen',
             arguments=['-d', str(nav_share / 'config/navigation.rviz')],
             parameters=[{'use_sim_time': True}],
             condition=IfCondition(LaunchConfiguration('rviz'))),
        OpaqueFunction(function=delayed_nav2),
    ])
