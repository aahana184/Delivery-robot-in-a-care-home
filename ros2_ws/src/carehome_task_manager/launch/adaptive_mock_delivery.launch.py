"""Short-duration policy/transport fixture; never launch beside real Nav2."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    fixture=str(Path(get_package_share_directory('carehome_task_manager'))/'config/mock_destinations.json')
    action='mock_adaptive/navigate_to_pose'
    return LaunchDescription([
        Node(package='carehome_task_manager',executable='mock_navigation_server',output='screen',
             parameters=[{'navigation_action':action,'duration_s':.7,'block_first_goal':True}]),
        Node(package='carehome_task_manager',executable='delivery_task_manager',output='screen',
             parameters=[{'destinations_file':fixture,'allow_test_fixtures':True,
                          'navigation_action':action,'use_sim_time':False,'policy_mode':'adaptive',
                          'blockage_threshold_s':.4,'retry_cooldown_s':.3,
                          'request_timeout_s':30.0,'max_attempts':3}]),
    ])
