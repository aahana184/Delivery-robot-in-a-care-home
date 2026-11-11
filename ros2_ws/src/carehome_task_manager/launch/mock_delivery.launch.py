from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    fixture = str(Path(get_package_share_directory("carehome_task_manager"))
                  / "config/mock_destinations.json")
    return LaunchDescription([
        Node(package="carehome_task_manager", executable="mock_navigation_server", output="screen"),
        Node(package="carehome_task_manager", executable="delivery_task_manager", output="screen",
             parameters=[{"destinations_file": fixture, "allow_test_fixtures": True,
                          "navigation_action": "mock/navigate_to_pose", "use_sim_time": False}]),
    ])
