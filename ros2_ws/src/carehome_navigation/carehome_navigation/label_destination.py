"""Record the next RViz /goal_pose as a room label; never send navigation goals."""
import argparse
import json
import math
from pathlib import Path
import time

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from std_msgs.msg import String
from carehome_task_manager.node import durable_qos
from carehome_simulation.robots import mission_default_robot, robot_names, robot_profile
from .labels import readiness_margin_problem, save_label
from .mission_node import grid_from_message
from .robot_params import nav2_params_text


class LabelNode(Node):
    def __init__(self, options):
        super().__init__('label_destination')
        self.options = options
        self.state, self.grid = None, None
        self.received_map = 0
        self.received_state = 0
        self.done = False
        self.create_subscription(String, 'mission/state', self._state, durable_qos())
        self.create_subscription(OccupancyGrid, '/map', self._map, durable_qos())
        self.create_subscription(PoseStamped, '/goal_pose', self._pose, 10)
        self.get_logger().info('Use RViz 2D Goal Pose inside %s; this tool only labels the map' % options.room)

    def _state(self, message):
        self.state = json.loads(message.data)
        self.received_state = time.monotonic()

    def _map(self, message):
        try:
            self.grid = grid_from_message(message)
            self.received_map = time.monotonic()
        except ValueError:
            self.grid = None

    def _pose(self, message):
        try:
            now = time.monotonic()
            if (self.grid is None or self.state is None or now-self.received_map > 5
                    or now-self.received_state > 5 or message.header.frame_id != 'map'
                    or self.state['phase'] not in ('EXPLORING', 'WAITING_DESTINATIONS')):
                raise ValueError('wait for fresh mission/map data in the exploration or label phase')
            q = message.pose.orientation
            if (not all(math.isfinite(v) for v in (q.x, q.y, q.z, q.w))
                    or abs(q.x)+abs(q.y) > 1e-5 or abs(q.z*q.z+q.w*q.w-1) > 1e-3):
                raise ValueError('orientation must be planar and normalized')
            pose = (message.pose.position.x, message.pose.position.y, 2*math.atan2(q.z, q.w))
            save_label(self.options.file, self.state['map_session_id'], self.grid,
                       self.options.room, pose, self.options.clearance)
            self.get_logger().info('saved %s in %s' % (self.options.room, self.options.file))
            problem = readiness_margin_problem(self.grid, pose, self.options.clearance,
                                               self.options.stop_tolerance)
            if problem:
                self.get_logger().warning('%s: %s' % (self.options.room, problem))
            self.done = True
        except (OSError, ValueError, TypeError, KeyError) as exc:
            self.get_logger().error(str(exc))


def main(args=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--file', required=True)
    parser.add_argument('--room', required=True)
    parser.add_argument('--robot', default=mission_default_robot(), choices=robot_names(),
                        help='robot the mission runs with (same default as mission.launch.py); '
                             'sets the clear floor a label needs')
    parser.add_argument('--clearance', type=float, default=None,
                        help="clear radius a label needs in metres; default is the robot's")
    parser.add_argument('--stop-tolerance', type=float, default=None,
                        help="Nav2 XY stop tolerance the mission adds for readiness; default is the robot's")
    options, ros_args = parser.parse_known_args(args)
    if options.clearance is None:
        options.clearance = robot_profile(options.robot)['exploration_clearance_m']
    if options.stop_tolerance is None:
        # The same value mission.launch.py passes to the mission as goal_position_tolerance_m.
        share = Path(get_package_share_directory('carehome_navigation'))
        controller = yaml.safe_load(nav2_params_text(share/'config', options.robot))[
            'controller_server']['ros__parameters']
        options.stop_tolerance = float(controller['general_goal_checker']['xy_goal_tolerance'])
    rclpy.init(args=ros_args)
    node = LabelNode(options)
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.2)
    except KeyboardInterrupt:
        return 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 0
