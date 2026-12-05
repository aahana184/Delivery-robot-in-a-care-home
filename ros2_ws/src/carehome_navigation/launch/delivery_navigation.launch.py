"""Full delivery stack in Gazebo: care home + fresh SLAM + Nav2 + task manager + blockage detector.

The task manager navigates with real Nav2 (action `navigate_to_pose`) to the
test-fixture room poses in config/carehome_destinations.json and reads the
detector's evidence on `delivery/blockage`. It starts with no readiness grant
and no requests: a mission controller (or a test) must grant DELIVERY ownership
and publish requests. Exploration is not part of this launch.

With world:=care_home_people it also starts people_walker, which walks the two S2
people once readiness is granted. If CAREHOME_LOG_DIR is set, the walker keeps a
summary (including the closest robot-person distance) in people.json there.
"""
import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from carehome_simulation.robots import circumscribed_radius, default_robot, robot_names, robot_profile


def people_walker(context):
    """The S2 people walker, only for the people world."""
    if LaunchConfiguration('world').perform(context) != 'care_home_people':
        return []
    robot = robot_profile(LaunchConfiguration('robot').perform(context))
    log_dir = os.environ.get('CAREHOME_LOG_DIR', '')
    return [Node(package='carehome_task_manager', executable='people_walker',
                 name='people_walker', output='screen',
                 parameters=[{'use_sim_time': True,
                              'robot_radius_m': circumscribed_radius(robot),
                              'summary_file': str(Path(log_dir) / 'people.json') if log_dir else ''}])]


def generate_launch_description():
    nav_share = Path(get_package_share_directory('carehome_navigation'))
    destinations = str(nav_share / 'config/carehome_destinations.json')
    arg = LaunchConfiguration
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='care_home_blocked',
                              choices=['care_home', 'care_home_blocked', 'care_home_all_blocked', 'care_home_people']),
        DeclareLaunchArgument('robot', default_value=default_robot(), choices=robot_names()),
        DeclareLaunchArgument('doorway_look_first', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('gui', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('policy_mode', default_value='adaptive', choices=['adaptive', 'baseline', 'fixed_order']),
        DeclareLaunchArgument('blockage_threshold_s', default_value='20.0'),
        DeclareLaunchArgument('retry_cooldown_s', default_value='20.0'),
        DeclareLaunchArgument('enforce_adaptive_attempt_timeout', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('attempt_timeout_s', default_value='180.0'),
        DeclareLaunchArgument('request_timeout_s', default_value='300.0'),
        DeclareLaunchArgument('max_attempts', default_value='3'),
        DeclareLaunchArgument('no_progress_s', default_value='30.0'),
        # The task manager raises a transport staff alert if a goal has no result
        # after result_timeout_s (default 120 s). A clear Room 3 trip takes ~135 s
        # in Gazebo, so 120 s gave a false alert; stuck goals are handled by the
        # blockage detector and request_timeout_s instead.
        DeclareLaunchArgument('result_timeout_s', default_value='300.0'),
        GroupAction(scoped=True, actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(nav_share / 'launch/navigation.launch.py')),
            launch_arguments={'world': arg('world'), 'robot': arg('robot'), 'gui': arg('gui'),
                              'rviz': arg('rviz'), 'allow_topic_goals': 'false',
                              'doorway_look_first': arg('doorway_look_first')}.items())]),
        Node(package='carehome_task_manager', executable='delivery_task_manager',
             name='delivery_task_manager', output='screen',
             parameters=[{
                 'use_sim_time': True,
                 'destinations_file': destinations,
                 'allow_test_fixtures': True,
                 'navigation_action': 'navigate_to_pose',
                 'policy_mode': ParameterValue(arg('policy_mode'), value_type=str),
                 'blockage_threshold_s': ParameterValue(arg('blockage_threshold_s'), value_type=float),
                 'retry_cooldown_s': ParameterValue(arg('retry_cooldown_s'), value_type=float),
                 'enforce_adaptive_attempt_timeout': ParameterValue(arg('enforce_adaptive_attempt_timeout'), value_type=bool),
                 'attempt_timeout_s': ParameterValue(arg('attempt_timeout_s'), value_type=float),
                 'request_timeout_s': ParameterValue(arg('request_timeout_s'), value_type=float),
                 'max_attempts': ParameterValue(arg('max_attempts'), value_type=int),
                 'result_timeout_s': ParameterValue(arg('result_timeout_s'), value_type=float),
             }]),
        Node(package='carehome_navigation', executable='blockage_detector',
             name='blockage_detector', output='screen',
             parameters=[{
                 'use_sim_time': True,
                 'destinations_file': destinations,
                 'no_progress_s': ParameterValue(arg('no_progress_s'), value_type=float),
             }]),
        OpaqueFunction(function=people_walker),
    ])
