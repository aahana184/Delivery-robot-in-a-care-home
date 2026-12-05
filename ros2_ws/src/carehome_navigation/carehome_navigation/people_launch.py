"""Launch helper for the S2 walking people, shared by the delivery and mission launches."""
import os
from pathlib import Path

from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from carehome_simulation.robots import circumscribed_radius, robot_profile

PEOPLE_WORLD = 'care_home_people'


def people_walker(context):
    """Start people_walker for world care_home_people only.

    The walker keeps the people still until delivery readiness is granted. If
    CAREHOME_LOG_DIR is set, it keeps a summary in people.json there.
    """
    if LaunchConfiguration('world').perform(context) != PEOPLE_WORLD:
        return []
    robot = robot_profile(LaunchConfiguration('robot').perform(context))
    log_dir = os.environ.get('CAREHOME_LOG_DIR', '')
    return [Node(package='carehome_task_manager', executable='people_walker',
                 name='people_walker', output='screen',
                 parameters=[{'use_sim_time': True,
                              'robot_radius_m': circumscribed_radius(robot),
                              'summary_file': str(Path(log_dir) / 'people.json') if log_dir else ''}])]
