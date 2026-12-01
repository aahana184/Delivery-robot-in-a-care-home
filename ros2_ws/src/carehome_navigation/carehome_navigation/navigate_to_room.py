"""Send one NavigateToPose goal to a room and report whether the robot got there.

Run alongside `ros2 launch carehome_navigation navigation.launch.py`.
Exit code 0 only when Nav2 reports SUCCEEDED and (if the simulator diagnostic
is available) the robot's real position is inside the requested room.
Ground truth is read for evaluation only; it never influences the goal.
"""
import argparse
import json
import math
import sys
import time
from pathlib import Path

import rclpy
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.time import Time
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformListener

from carehome_navigation.room_goal import goal_for, inside_room, load_fixture, yaw_to_quaternion

STATUS_NAMES = {GoalStatus.STATUS_SUCCEEDED: 'SUCCEEDED', GoalStatus.STATUS_ABORTED: 'ABORTED',
                GoalStatus.STATUS_CANCELED: 'CANCELED', GoalStatus.STATUS_UNKNOWN: 'UNKNOWN'}


class RoomNavigator(Node):
    def __init__(self, action_name):
        super().__init__('navigate_to_room', parameter_overrides=[
            Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.client = ActionClient(self, NavigateToPose, action_name)
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.truth = None
        self.truth_yaw = 0.0
        self.feedback = None
        self.create_subscription(TFMessage, '/simulation/ground_truth', self._truth, 10)

    def _truth(self, message):
        for transform in message.transforms:
            if transform.child_frame_id == 'carehome_robot':
                self.truth = transform.transform.translation
                q = transform.transform.rotation
                self.truth_yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                                            1.0 - 2.0 * (q.y * q.y + q.z * q.z))

    def _feedback(self, message):
        self.feedback = message.feedback

    def spin_until(self, condition, limit, what):
        deadline = time.monotonic() + limit
        while not condition():
            if time.monotonic() > deadline:
                raise TimeoutError('timed out after %.0f s waiting for %s' % (limit, what))
            rclpy.spin_once(self, timeout_sec=0.1)

    def wait_until_active(self, lifecycle_node, limit):
        client = self.create_client(GetState, lifecycle_node + '/get_state')
        deadline = time.monotonic() + limit
        while True:
            if client.wait_for_service(timeout_sec=1.0):
                future = client.call_async(GetState.Request())
                self.spin_until(future.done, 5, lifecycle_node + ' state')
                if future.result() and future.result().current_state.id == State.PRIMARY_STATE_ACTIVE:
                    break
            if time.monotonic() > deadline:
                raise TimeoutError('%s did not become active within %.0f s' % (lifecycle_node, limit))
            rclpy.spin_once(self, timeout_sec=0.5)
        self.destroy_client(client)

    def map_pose(self):
        t = self.tf.lookup_transform('map', 'base_footprint', Time()).transform
        return t.translation.x, t.translation.y

    def wait_ready(self, action_name, limit):
        self.spin_until(lambda: self.tf.can_transform('map', 'base_footprint', Time()),
                        limit, 'map -> base_footprint (SLAM)')
        if not self.client.wait_for_server(timeout_sec=limit):
            raise TimeoutError('Nav2 action server %r not available' % action_name)
        # The action server exists before bt_navigator is active and rejects goals until then.
        self.wait_until_active('bt_navigator', limit)

    def navigate(self, x, y, yaw, timeout, label):
        """Send one map-frame goal and wait for Nav2's terminal result.

        Returns status, wall time, recoveries and Nav2's error fields. On timeout
        the goal is cancelled and TimeoutError is raised.
        """
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y = x, y
        o = goal.pose.pose.orientation
        o.x, o.y, o.z, o.w = yaw_to_quaternion(yaw)

        self.feedback = None
        started = time.monotonic()
        future = self.client.send_goal_async(goal, feedback_callback=self._feedback)
        self.spin_until(future.done, 30, 'goal acceptance')
        goal_handle = future.result()
        if not goal_handle.accepted:
            raise RuntimeError('Nav2 rejected the goal')
        print(json.dumps({'event': 'goal_accepted', 'room': label}), flush=True)

        result_future = goal_handle.get_result_async()
        last_print = 0.0
        try:
            while not result_future.done():
                if time.monotonic() > started + timeout:
                    raise TimeoutError('navigation exceeded %.0f s' % timeout)
                rclpy.spin_once(self, timeout_sec=0.1)
                if self.feedback is not None and time.monotonic() - last_print > 3:
                    last_print = time.monotonic()
                    print(json.dumps({'event': 'feedback', 'room': label,
                                      'distance_remaining_m': round(self.feedback.distance_remaining, 2),
                                      'recoveries': self.feedback.number_of_recoveries}), flush=True)
        except BaseException:
            cancel = goal_handle.cancel_goal_async()
            try:
                self.spin_until(cancel.done, 5, 'goal cancellation')
                # Acceptance is not the end: Nav2 rejects (aborts) a new goal sent
                # while this one is still winding down, so wait for its result.
                self.spin_until(result_future.done, 20, 'cancelled goal to finish')
            except TimeoutError:
                pass
            raise
        result = result_future.result()
        return {'nav2_status': STATUS_NAMES.get(result.status, str(result.status)),
                'wall_seconds': round(time.monotonic() - started, 1),
                'recoveries': self.feedback.number_of_recoveries if self.feedback else 0,
                'error_code': getattr(result.result, 'error_code', None),
                'error_msg': getattr(result.result, 'error_msg', '')}

    def truth_now(self, wait=3.0):
        """Latest simulator pose (evaluation only), or None if the diagnostic is missing."""
        try:
            self.spin_until(lambda: self.truth is not None, wait, 'ground truth')
        except TimeoutError:
            return None
        return self.truth


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--room', default='room_2')
    parser.add_argument('--fixture', default=str(
        Path(get_package_share_directory('carehome_navigation')) / 'config/room_goals.json'))
    parser.add_argument('--action', default='navigate_to_pose')
    parser.add_argument('--startup-timeout', type=float, default=120.0,
                        help='wall seconds to wait for Nav2 and the SLAM transform')
    parser.add_argument('--timeout', type=float, default=300.0,
                        help='wall seconds allowed for the navigation itself')
    args = parser.parse_args(argv if argv is not None else rclpy.utilities.remove_ros_args(sys.argv)[1:])

    fixture = load_fixture(args.fixture)
    x, y, yaw = goal_for(fixture, args.room)
    rclpy.init()
    node = RoomNavigator(args.action)
    report = {'room': args.room, 'goal_map': {'x': x, 'y': y, 'yaw': yaw},
              'test_fixture': fixture.get('test_fixture', False)}
    try:
        node.wait_ready(args.action, args.startup_timeout)
        report['start_map'] = dict(zip(('x', 'y'), node.map_pose()))
        report.update(node.navigate(x, y, yaw, args.timeout, args.room))
        final = node.map_pose()
        report['final_map'] = {'x': final[0], 'y': final[1]}
        report['final_error_m'] = round(math.hypot(final[0] - x, final[1] - y), 3)

        # Evaluation only: where did the robot really end up?
        truth = node.truth_now()
        report['ground_truth_world'] = None  # diagnostic missing; Nav2 result still decides
        if truth is not None:
            report['ground_truth_world'] = {'x': round(truth.x, 3), 'y': round(truth.y, 3)}
            report['inside_room'] = inside_room(fixture, args.room, truth.x, truth.y)
        ok = report['nav2_status'] == 'SUCCEEDED' and report.get('inside_room') is not False
        report['passed'] = ok
        print(json.dumps(report, sort_keys=True), flush=True)
        return 0 if ok else 1
    except (TimeoutError, RuntimeError) as error:
        report.update({'passed': False, 'error': str(error)})
        print(json.dumps(report, sort_keys=True), flush=True)
        return 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
