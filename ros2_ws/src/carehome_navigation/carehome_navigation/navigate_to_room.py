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
        self.feedback = None
        self.create_subscription(TFMessage, '/simulation/ground_truth', self._truth, 10)

    def _truth(self, message):
        for transform in message.transforms:
            if transform.child_frame_id == 'carehome_robot':
                self.truth = transform.transform.translation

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
    goal_handle = None
    report = {'room': args.room, 'goal_map': {'x': x, 'y': y, 'yaw': yaw},
              'test_fixture': fixture.get('test_fixture', False)}
    try:
        node.spin_until(lambda: node.tf.can_transform('map', 'base_footprint', Time()),
                        args.startup_timeout, 'map -> base_footprint (SLAM)')
        if not node.client.wait_for_server(timeout_sec=args.startup_timeout):
            raise TimeoutError('Nav2 action server %r not available' % args.action)
        # The action server exists before bt_navigator is active and rejects goals until then.
        node.wait_until_active('bt_navigator', args.startup_timeout)
        report['start_map'] = dict(zip(('x', 'y'), node.map_pose()))

        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = node.get_clock().now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y = x, y
        q = yaw_to_quaternion(yaw)
        o = goal.pose.pose.orientation
        o.x, o.y, o.z, o.w = q

        started = time.monotonic()
        future = node.client.send_goal_async(goal, feedback_callback=node._feedback)
        node.spin_until(future.done, 30, 'goal acceptance')
        goal_handle = future.result()
        if not goal_handle.accepted:
            raise RuntimeError('Nav2 rejected the goal')
        print(json.dumps({'event': 'goal_accepted', 'room': args.room}), flush=True)

        result_future = goal_handle.get_result_async()
        last_print = 0.0
        deadline = started + args.timeout
        while not result_future.done():
            if time.monotonic() > deadline:
                raise TimeoutError('navigation exceeded %.0f s' % args.timeout)
            rclpy.spin_once(node, timeout_sec=0.1)
            if node.feedback is not None and time.monotonic() - last_print > 3:
                last_print = time.monotonic()
                print(json.dumps({'event': 'feedback',
                                  'distance_remaining_m': round(node.feedback.distance_remaining, 2),
                                  'recoveries': node.feedback.number_of_recoveries}), flush=True)
        result = result_future.result()
        goal_handle = None
        status = STATUS_NAMES.get(result.status, str(result.status))
        report.update({'nav2_status': status, 'wall_seconds': round(time.monotonic() - started, 1),
                       'recoveries': node.feedback.number_of_recoveries if node.feedback else 0,
                       'error_code': getattr(result.result, 'error_code', None),
                       'error_msg': getattr(result.result, 'error_msg', '')})
        final = node.map_pose()
        report['final_map'] = {'x': final[0], 'y': final[1]}
        report['final_error_m'] = round(math.hypot(final[0] - x, final[1] - y), 3)

        # Evaluation only: where did the robot really end up?
        try:
            node.spin_until(lambda: node.truth is not None, 3, 'ground truth')
        except TimeoutError:
            report['ground_truth_world'] = None  # diagnostic missing; Nav2 result still decides
        if node.truth is not None:
            report['ground_truth_world'] = {'x': round(node.truth.x, 3), 'y': round(node.truth.y, 3)}
            report['inside_room'] = inside_room(fixture, args.room, node.truth.x, node.truth.y)
        ok = status == 'SUCCEEDED' and report.get('inside_room') is not False
        report['passed'] = ok
        print(json.dumps(report, sort_keys=True), flush=True)
        return 0 if ok else 1
    except (TimeoutError, RuntimeError) as error:
        report.update({'passed': False, 'error': str(error)})
        print(json.dumps(report, sort_keys=True), flush=True)
        return 1
    finally:
        if goal_handle is not None:
            cancel = goal_handle.cancel_goal_async()
            try:
                node.spin_until(cancel.done, 5, 'goal cancellation')
            except TimeoutError:
                pass
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
