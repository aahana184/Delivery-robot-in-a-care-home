"""One fresh SLAM instance, sensor frontiers, real Nav2 delivery and detector."""
from pathlib import Path
import uuid
import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, GroupAction, IncludeLaunchDescription,
                            OpaqueFunction, RegisterEventHandler)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from carehome_navigation.people_launch import people_walker
from carehome_navigation.robot_params import nav2_params_text
from carehome_simulation.robots import mission_default_robot, robot_names, robot_profile
from carehome_simulation.slam_params import slam_parameters


def stop_with_tf_observer(_event, context):
    if context.is_shutdown:
        return []
    return [EmitEvent(event=Shutdown(reason='TF ownership observer exited; stop mission'))]


def generate_launch_description():
    share = Path(get_package_share_directory('carehome_navigation'))
    arg = LaunchConfiguration
    run_id, map_session = uuid.uuid4().hex, uuid.uuid4().hex
    def value(name, kind=float):
        return ParameterValue(arg(name), value_type=kind)
    def mission_node(context):
        # Same disc radius as the authority and Transition controller in navigation.launch.py.
        robot = robot_profile(arg('robot').perform(context))
        clearance = arg('clearance_m').perform(context)
        clearance = float(clearance) if clearance else float(robot['exploration_clearance_m'])
        # Same Nav2 settings navigation.launch.py loads for this robot: the authority
        # rejects requests whose stop tolerance differs from its own.
        controller = yaml.safe_load(nav2_params_text(share/'config', robot['name']))[
            'controller_server']['ros__parameters']
        goal_tolerance = float(controller['general_goal_checker']['xy_goal_tolerance'])
        yaw_tolerance = float(controller['general_goal_checker']['yaw_goal_tolerance'])
        slam_share=Path(get_package_share_directory('carehome_simulation'))
        # The same merged SLAM settings mapping.launch.py gives slam_toolbox for this robot.
        mapper=slam_parameters(slam_share/'config', robot['name'])
        return [Node(package='carehome_navigation', executable='carehome_mission', output='screen',
                     parameters=[{'use_sim_time': True, 'run_id': run_id, 'map_session_id': map_session,
                                  'goal_position_tolerance_m': goal_tolerance,
                                  'goal_yaw_tolerance_rad': yaw_tolerance,
                                  'minimum_sensing_turn_rad': float(mapper['minimum_travel_heading']),
                                  'clearance_m': clearance,
                                  # Corridor first and door look-ins: on for the custom robot,
                                  # whose stopping disc makes the 1.2 m room doors narrow.
                                  'corridor_first': bool(robot.get('exploration_corridor_first', False)),
                                  'destinations_file': value('destinations_file', str),
                                  'exploration_timeout_s': value('exploration_timeout_s'),
                                  'frontier_timeout_s': value('frontier_timeout_s'),
                                  'tracking_allowance_m': value('tracking_allowance_m'),
                                  'start_transition_max_m': value('start_transition_max_m')}])]
    tf_observer = Node(package='carehome_simulation', executable='tf_ownership_probe',
                       name='mission_tf_ownership', output='screen',
                       parameters=[{'use_sim_time': True, 'publish_records': True}])
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='care_home', choices=['care_home', 'care_home_blocked', 'care_home_all_blocked', 'care_home_people']),
        # The custom delivery robot by default (robots.json mission_default_robot);
        # robot:=turtlebot3_burger selects the TurtleBot.
        DeclareLaunchArgument('robot', default_value=mission_default_robot(), choices=robot_names()),
        DeclareLaunchArgument('gui', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('destinations_file', default_value='/tmp/carehome_live_destinations.json'),
        DeclareLaunchArgument('policy_mode', default_value='adaptive', choices=['adaptive', 'baseline', 'fixed_order']),
        DeclareLaunchArgument('exploration_timeout_s', default_value='1200.0'),
        DeclareLaunchArgument('frontier_timeout_s', default_value='90.0'),
        DeclareLaunchArgument('clearance_m', default_value='',
                              description="Exploration safety disc radius; empty uses the robot's"),
        DeclareLaunchArgument('tracking_allowance_m', default_value='0.1'),
        DeclareLaunchArgument('start_transition_max_m', default_value='0.5'),
        DeclareLaunchArgument('request_timeout_s', default_value='900.0'),
        DeclareLaunchArgument('blockage_threshold_s', default_value='20.0'),
        DeclareLaunchArgument('retry_cooldown_s', default_value='20.0'),
        DeclareLaunchArgument('max_attempts', default_value='3'),
        # Set true for any fixed_order vs adaptive comparison: both controllers then get
        # the same per-attempt limit and the same Nav2 code-104 retry (as the pair runner does).
        DeclareLaunchArgument('enforce_adaptive_attempt_timeout', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('attempt_timeout_s', default_value='180.0'),
        GroupAction(scoped=True, actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(share/'launch/navigation.launch.py')),
            launch_arguments={'world': arg('world'), 'robot': arg('robot'),
                              'gui': arg('gui'), 'rviz': arg('rviz'), 'allow_unknown': 'false',
                              'clearance_m': arg('clearance_m'),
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
                          'max_attempts': value('max_attempts', int),
                          'enforce_adaptive_attempt_timeout': value('enforce_adaptive_attempt_timeout', bool),
                          'attempt_timeout_s': value('attempt_timeout_s')}]),
        Node(package='carehome_navigation', executable='blockage_detector', output='screen',
             parameters=[{'use_sim_time': True, 'destinations_file': value('destinations_file', str),
                          'watch_destinations': True}]),
        OpaqueFunction(function=mission_node),
        # S2 people stand still while the robot explores and walk once delivery starts.
        OpaqueFunction(function=people_walker),
    ])
