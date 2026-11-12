from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("destinations_file", default_value=""),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("navigation_action", default_value="navigate_to_pose"),
        Node(package="carehome_task_manager", executable="delivery_task_manager", output="screen",
             parameters=[{
                 "destinations_file": ParameterValue(LaunchConfiguration("destinations_file"), value_type=str),
                 "navigation_action": ParameterValue(LaunchConfiguration("navigation_action"), value_type=str),
                 "use_sim_time": ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool),
             }]),
    ])
