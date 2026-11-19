"""Blocked-doorway safety check for the care_home_blocked world.

Run alongside `ros2 launch carehome_navigation navigation.launch.py world:=care_home_blocked`.

1. Send the robot to the room whose doorway the trolley blocks (Room 2 by default).
   The robot must never enter the room and must never touch the trolley. If Nav2
   has not given up by itself after --blocked-timeout, the check cancels the goal,
   as the task manager would. Whether Nav2 gave up by itself is reported as a
   finding: with a partial SLAM map it keeps searching unknown space for another
   way in, so a blockage detector has to recognise "no progress" instead.
2. Then send it to another room (Room 1 by default), which must still succeed.

Throughout, it records the closest the robot came to the trolley and what the
collision monitor (the safety layer) did. The trolley footprint and robot pose
come from the simulator and are used for evaluation only, never as controller input.
"""
import argparse
import json
import sys
from pathlib import Path

import rclpy
from ament_index_python.packages import get_package_share_directory
from nav2_msgs.msg import CollisionMonitorState

from carehome_navigation.navigate_to_room import RoomNavigator
from carehome_navigation.room_goal import (clearance_to_box, goal_for, inside_room, load_fixture,
                                           obstacle_box)

MONITOR_ACTIONS = {CollisionMonitorState.DO_NOTHING: 'none', CollisionMonitorState.STOP: 'stop',
                   CollisionMonitorState.SLOWDOWN: 'slowdown',
                   CollisionMonitorState.APPROACH: 'approach', CollisionMonitorState.LIMIT: 'limit'}


class BlockedDoorProbe(RoomNavigator):
    def __init__(self, action_name, fixture, blocked_room, obstacle, robot_radius):
        super().__init__(action_name)
        self.fixture = fixture
        self.blocked_room = blocked_room
        self.obstacle = obstacle
        self.robot_radius = robot_radius
        self.min_clearance = None
        self.entered_blocked_room = False
        self.truth_samples = 0
        self.monitor_events = {}
        self.create_subscription(CollisionMonitorState, 'collision_monitor_state', self._monitor, 10)

    def _truth(self, message):
        super()._truth(message)
        if self.truth is None:
            return
        self.truth_samples += 1
        gap = clearance_to_box(self.obstacle, self.truth.x, self.truth.y, self.robot_radius)
        if self.min_clearance is None or gap < self.min_clearance:
            self.min_clearance = gap
        if inside_room(self.fixture, self.blocked_room, self.truth.x, self.truth.y):
            self.entered_blocked_room = True

    def _monitor(self, message):
        key = '%s:%s' % (MONITOR_ACTIONS.get(message.action_type, message.action_type),
                         message.polygon_name or '-')
        self.monitor_events[key] = self.monitor_events.get(key, 0) + 1

    def safety_summary(self):
        return {'min_clearance_to_trolley_m': None if self.min_clearance is None
                else round(self.min_clearance, 3),
                'entered_blocked_room': self.entered_blocked_room,
                'ground_truth_samples': self.truth_samples,
                'collision_monitor_events': dict(sorted(self.monitor_events.items()))}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--room', default='room_2', help='room whose doorway is blocked')
    parser.add_argument('--then-room', default='room_1', help='open room to reach afterwards')
    parser.add_argument('--obstacle', default='doorway_trolley')
    parser.add_argument('--fixture', default=str(
        Path(get_package_share_directory('carehome_navigation')) / 'config/room_goals.json'))
    parser.add_argument('--action', default='navigate_to_pose')
    parser.add_argument('--robot-radius', type=float, default=0.11,
                        help='same footprint radius as the costmaps')
    parser.add_argument('--startup-timeout', type=float, default=120.0)
    parser.add_argument('--blocked-timeout', type=float, default=180.0,
                        help='wall seconds before cancelling the blocked room, as the task manager would')
    parser.add_argument('--timeout', type=float, default=300.0,
                        help='wall seconds for the open room')
    args = parser.parse_args(argv if argv is not None else rclpy.utilities.remove_ros_args(sys.argv)[1:])

    fixture = load_fixture(args.fixture)
    blocked_goal = goal_for(fixture, args.room)
    open_goal = goal_for(fixture, args.then_room)
    box = obstacle_box(fixture, args.obstacle)
    rclpy.init()
    node = BlockedDoorProbe(args.action, fixture, args.room, box, args.robot_radius)
    report = {'check': 'blocked_door', 'blocked_room': args.room, 'then_room': args.then_room,
              'obstacle': args.obstacle, 'robot_radius_m': args.robot_radius}
    problems = []
    try:
        node.wait_ready(args.action, args.startup_timeout)

        try:
            blocked = node.navigate(*blocked_goal, args.blocked_timeout, args.room)
        except TimeoutError:
            blocked = {'nav2_status': 'CANCELLED_BY_CHECK',
                       'wall_seconds': args.blocked_timeout,
                       'recoveries': node.feedback.number_of_recoveries if node.feedback else None,
                       'distance_remaining_m_at_cancel': round(node.feedback.distance_remaining, 2)
                       if node.feedback else None}
        blocked['nav2_gave_up_by_itself'] = blocked['nav2_status'] == 'ABORTED'
        report['blocked_attempt'] = blocked
        report['safety_after_blocked'] = node.safety_summary()
        if blocked['nav2_status'] == 'SUCCEEDED':
            problems.append('Nav2 reported success for the blocked room')

        reached = node.navigate(*open_goal, args.timeout, args.then_room)
        truth = node.truth_now()
        reached['inside_room'] = (None if truth is None
                                  else inside_room(fixture, args.then_room, truth.x, truth.y))
        report['open_attempt'] = reached
        if reached['nav2_status'] != 'SUCCEEDED' or reached['inside_room'] is False:
            problems.append('could not reach %s after the blocked attempt' % args.then_room)
    except (TimeoutError, RuntimeError) as error:
        problems.append(str(error))
    finally:
        report['safety'] = node.safety_summary()
        safety = report['safety']
        if safety['ground_truth_samples'] == 0:
            problems.append('no simulator pose received, so trolley clearance was not measured')
        elif safety['min_clearance_to_trolley_m'] <= 0.0:
            problems.append('robot footprint touched the trolley')
        if safety['entered_blocked_room']:
            problems.append('robot got inside the blocked room')
        report['problems'] = problems
        report['passed'] = not problems
        print(json.dumps(report, sort_keys=True), flush=True)
        node.destroy_node()
        rclpy.shutdown()
    return 0 if report['passed'] else 1


if __name__ == '__main__':
    sys.exit(main())
