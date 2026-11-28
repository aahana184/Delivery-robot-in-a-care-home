"""One fresh SLAM instance, sensor frontiers, real Nav2 delivery and detector."""
from pathlib import Path
import uuid
import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, GroupAction, IncludeLaunchDescription,
                            RegisterEventHandler)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def stop_with_tf_observer(_event, context):
    if context.is_shutdown:
        return []
    return [EmitEvent(event=Shutdown(reason='TF ownership observer exited; stop mission'))]


def generate_launch_description():
    share = Path(get_package_share_directory('carehome_navigation'))
    nav2_params = share/'config/nav2_params.yaml'
    controller = yaml.safe_load(nav2_params.read_text())['controller_server']['ros__parameters']
    goal_tolerance = float(controller['general_goal_checker']['xy_goal_tolerance'])
    arg = LaunchConfiguration
    run_id, map_session = uuid.uuid4().hex, uuid.uuid4().hex
    def value(name, kind=float):
        return ParameterValue(arg(name), value_type=kind)
    tf_observer = Node(package='carehome_simulation', executable='tf_ownership_probe',
                       name='mission_tf_ownership', output='screen',
                       parameters=[{'use_sim_time': True, 'publish_records': True}])
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='care_home', choices=['care_home', 'care_home_blocked']),
        DeclareLaunchArgument('gui', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('destinations_file', default_value='/tmp/carehome_live_destinations.json'),
        DeclareLaunchArgument('policy_mode', default_value='adaptive', choices=['adaptive', 'baseline']),
        DeclareLaunchArgument('exploration_timeout_s', default_value='1200.0'),
        DeclareLaunchArgument('frontier_timeout_s', default_value='90.0'),
        DeclareLaunchArgument('tracking_allowance_m', default_value='0.1'),
        DeclareLaunchArgument('start_transition_max_m', default_value='0.5'),
        # Development readiness thresholds; neither defaults nor loop-search
        # settings constitute generally validated exploration completion.
        DeclareLaunchArgument('readiness_plateau_s', default_value='60.0'),
        DeclareLaunchArgument('readiness_growth_m2', default_value='0.05'),
        DeclareLaunchArgument('readiness_information_m2', default_value='0.05'),
        DeclareLaunchArgument('readiness_correction_m', default_value='0.1'),
        DeclareLaunchArgument('readiness_correction_rad', default_value='0.05'),
        DeclareLaunchArgument('request_timeout_s', default_value='900.0'),
        DeclareLaunchArgument('blockage_threshold_s', default_value='20.0'),
        DeclareLaunchArgument('retry_cooldown_s', default_value='20.0'),
        DeclareLaunchArgument('max_attempts', default_value='3'),
        GroupAction(scoped=True, actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(share/'launch/navigation.launch.py')),
            launch_arguments={'world': arg('world'), 'gui': arg('gui'), 'rviz': arg('rviz'),
                              'params_file': str(nav2_params), 'allow_unknown': 'false',
                              'tracking_allowance_m':arg('tracking_allowance_m'),
                              'start_transition_max_m':arg('start_transition_max_m'),
                              'allow_topic_goals': 'false'}.items())]),
        RegisterEventHandler(OnProcessExit(target_action=tf_observer, on_exit=stop_with_tf_observer)),
        tf_observer,
        Node(package='carehome_task_manager', executable='delivery_task_manager', output='screen',
             parameters=[{'use_sim_time': True, 'run_id': run_id,
                          'destinations_file': value('destinations_file', str),
                          'defer_destinations': True, 'allow_test_fixtures': False,
                          'readiness_lease_s': 3.0, 'result_timeout_s': 300.0,
                          'policy_mode': value('policy_mode', str),
                          'request_timeout_s': value('request_timeout_s'),
                          'blockage_threshold_s': value('blockage_threshold_s'),
                          'retry_cooldown_s': value('retry_cooldown_s'),
                          'max_attempts': value('max_attempts', int)}]),
        Node(package='carehome_navigation', executable='blockage_detector', output='screen',
             parameters=[{'use_sim_time': True, 'destinations_file': value('destinations_file', str),
                          'watch_destinations': True}]),
        Node(package='carehome_navigation', executable='carehome_mission', output='screen',
             parameters=[{'use_sim_time': True, 'run_id': run_id, 'map_session_id': map_session,
                          'goal_position_tolerance_m': goal_tolerance,
                          'destinations_file': value('destinations_file', str),
                          'exploration_timeout_s': value('exploration_timeout_s'),
                          'frontier_timeout_s': value('frontier_timeout_s'),
                          'tracking_allowance_m': value('tracking_allowance_m'),
                          'start_transition_max_m': value('start_transition_max_m'),
                          'readiness_plateau_s': value('readiness_plateau_s'),
                          'readiness_growth_m2': value('readiness_growth_m2'),
                          'readiness_information_m2': value('readiness_information_m2'),
                          'readiness_correction_m': value('readiness_correction_m'),
                          'readiness_correction_rad': value('readiness_correction_rad')}]),
    ])
