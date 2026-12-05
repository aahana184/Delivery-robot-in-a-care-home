from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("destinations_file", default_value=""),
        DeclareLaunchArgument("policy_mode", default_value="baseline", choices=["baseline", "adaptive", "fixed_order"]),
        DeclareLaunchArgument("blockage_threshold_s", default_value="20.0"),
        DeclareLaunchArgument("retry_cooldown_s", default_value="20.0"),
        DeclareLaunchArgument("attempt_timeout_s", default_value="180.0"),
        DeclareLaunchArgument("request_timeout_s", default_value="300.0"),
        DeclareLaunchArgument("max_attempts", default_value="3"),
        DeclareLaunchArgument("enforce_adaptive_attempt_timeout", default_value="false", choices=["true", "false"]),
        # A clear Room 3 trip takes about 135 s in Gazebo; the node's 120 s default gave
        # false transport staff alerts, so match the other delivery launches.
        DeclareLaunchArgument("result_timeout_s", default_value="300.0"),
        DeclareLaunchArgument("response_timeout_s", default_value="30.0"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("navigation_action", default_value="navigate_to_pose"),
        Node(package="carehome_task_manager", executable="delivery_task_manager", output="screen",
             parameters=[{
                 "policy_mode": ParameterValue(LaunchConfiguration("policy_mode"), value_type=str),
                 "blockage_threshold_s": ParameterValue(LaunchConfiguration("blockage_threshold_s"), value_type=float),
                 "retry_cooldown_s": ParameterValue(LaunchConfiguration("retry_cooldown_s"), value_type=float),
                 "attempt_timeout_s": ParameterValue(LaunchConfiguration("attempt_timeout_s"), value_type=float),
                 "request_timeout_s": ParameterValue(LaunchConfiguration("request_timeout_s"), value_type=float),
                 "max_attempts": ParameterValue(LaunchConfiguration("max_attempts"), value_type=int),
                 "enforce_adaptive_attempt_timeout": ParameterValue(
                     LaunchConfiguration("enforce_adaptive_attempt_timeout"), value_type=bool),
                 "result_timeout_s": ParameterValue(LaunchConfiguration("result_timeout_s"), value_type=float),
                 "response_timeout_s": ParameterValue(LaunchConfiguration("response_timeout_s"), value_type=float),
                 "destinations_file": ParameterValue(LaunchConfiguration("destinations_file"), value_type=str),
                 "navigation_action": ParameterValue(LaunchConfiguration("navigation_action"), value_type=str),
                 "use_sim_time": ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool),
             }]),
    ])
