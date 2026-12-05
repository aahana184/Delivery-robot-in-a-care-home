"""Fresh sensor-based mapping; no map loader, AMCL, Nav2 or mission controller."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from carehome_simulation.robots import default_robot, robot_names
from carehome_simulation.slam_params import slam_params_for


def generate_launch_description():
    share=Path(get_package_share_directory('carehome_simulation'))
    slam=Path(get_package_share_directory('slam_toolbox'))
    def slam_toolbox(context):
        # slam.yaml plus the selected robot's own values (its lidar range), merged into one file.
        robot=LaunchConfiguration('robot').perform(context)
        return [IncludeLaunchDescription(PythonLaunchDescriptionSource(str(slam/'launch/online_async_launch.py')),
                                         launch_arguments={'slam_params_file':str(slam_params_for(share/'config',robot)),
                                                           'use_sim_time':'true','autostart':'true',
                                                           'use_lifecycle_manager':'false'}.items())]
    return LaunchDescription([
        DeclareLaunchArgument('world',default_value='care_home',choices=['care_home','care_home_blocked', 'care_home_all_blocked', 'care_home_people']),
        DeclareLaunchArgument('robot',default_value=default_robot(),choices=robot_names()),
        DeclareLaunchArgument('gui',default_value='false'),
        DeclareLaunchArgument('rviz',default_value='true'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(share/'launch/simulation.launch.py')),
                                 launch_arguments={'world':LaunchConfiguration('world'),
                                                   'robot':LaunchConfiguration('robot'),
                                                   'gui':LaunchConfiguration('gui')}.items()),
        OpaqueFunction(function=slam_toolbox),
        Node(package='rviz2',executable='rviz2',name='rviz2',output='screen',
             arguments=['-d',str(share/'config/mapping.rviz')],parameters=[{'use_sim_time':True}],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
