from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument,
                            EmitEvent, ExecuteProcess, RegisterEventHandler)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = Path(get_package_share_directory("carehome_simulation"))
    robot = Path(get_package_share_directory("turtlebot3_gazebo"))
    processes = [
        ExecuteProcess(cmd=["gz", "sim", "-r", "-s", "--headless-rendering", "-v", "2",
                            str(share / "worlds/minimal_room.sdf")], output="screen"),
        Node(package="ros_gz_bridge", executable="parameter_bridge", output="screen",
             parameters=[{"config_file": str(share / "config/bridge.yaml"), "use_sim_time": True}]),
        Node(package="robot_state_publisher", executable="robot_state_publisher", output="screen",
             parameters=[{"use_sim_time": True,
                          "robot_description": (robot / "urdf/turtlebot3_burger.urdf").read_text()}]),
        ExecuteProcess(cmd=["gz", "sim", "-g", "-v", "2"], output="screen",
                       condition=IfCondition(LaunchConfiguration("gui"))),
    ]
    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="false"),
        AppendEnvironmentVariable("GZ_SIM_RESOURCE_PATH", str(robot / "models")),
        *[RegisterEventHandler(OnProcessExit(
            target_action=process,
            on_exit=[EmitEvent(event=Shutdown(reason="simulation process exited"))]))
          for process in processes],
        *processes,
    ])
