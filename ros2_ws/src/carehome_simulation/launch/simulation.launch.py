import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument,
                            EmitEvent, ExecuteProcess, OpaqueFunction, RegisterEventHandler)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from carehome_simulation.robots import (default_robot, model_path, render_world, robot_names,
                                        robot_profile, urdf_path)


def stop_with_simulation(_event, context):
    # Avoid repeated shutdown events when this launch is included with lifecycle nodes.
    if context.is_shutdown:
        return []
    return [EmitEvent(event=Shutdown(reason="simulation process exited"))]


def launch_simulation(context):
    share = Path(get_package_share_directory("carehome_simulation"))
    robot = robot_profile(LaunchConfiguration("robot").perform(context))
    world = LaunchConfiguration("world").perform(context)
    # The world file names one robot; run a copy that holds the selected one.
    world_file = render_world(share / "worlds" / (world + ".sdf"), robot)
    gui_command = ["gz", "sim", "-g", "-v", "2"]
    if world != "minimal_room":
        gui_command += ["--gui-config", str(share / "config/care_home_gui.config")]
    server = ["gz", "sim", "-r", "-s", "-v", "2"]
    if os.environ.get("CAREHOME_GZ_RENDERING", "egl") == "egl":
        server.append("--headless-rendering")
    elif os.environ["CAREHOME_GZ_RENDERING"] != "display":
        raise ValueError("CAREHOME_GZ_RENDERING must be egl or display")
    if "CAREHOME_GZ_SEED" in os.environ:
        server.extend(["--seed", str(int(os.environ["CAREHOME_GZ_SEED"]))])
    processes = [
        ExecuteProcess(cmd=[*server, str(world_file)], output="screen"),
        Node(package="ros_gz_bridge", executable="parameter_bridge", output="screen",
             parameters=[{"config_file": str(share / "config/bridge.yaml"), "use_sim_time": True}]),
        Node(package="robot_state_publisher", executable="robot_state_publisher", output="screen",
             parameters=[{"use_sim_time": True,
                          "robot_description": urdf_path(robot).read_text()}]),
        ExecuteProcess(cmd=gui_command, output="screen",
                       condition=IfCondition(LaunchConfiguration("gui"))),
    ]
    return [
        AppendEnvironmentVariable("GZ_SIM_RESOURCE_PATH", str(share / "models")),
        AppendEnvironmentVariable("GZ_SIM_RESOURCE_PATH", str(model_path(robot))),
        *[RegisterEventHandler(OnProcessExit(
            target_action=process,
            on_exit=stop_with_simulation))
          for process in processes],
        *processes,
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="false"),
        DeclareLaunchArgument("world", default_value="minimal_room",
                             choices=["minimal_room", "care_home", "care_home_blocked", "care_home_all_blocked", "care_home_people"]),
        DeclareLaunchArgument("robot", default_value=default_robot(), choices=robot_names(),
                              description="Robot model to simulate (config/robots.json)"),
        OpaqueFunction(function=launch_simulation),
    ])
