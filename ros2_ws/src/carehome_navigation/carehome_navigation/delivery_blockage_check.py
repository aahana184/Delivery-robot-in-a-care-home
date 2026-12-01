"""End-to-end adaptive delivery check with live blockage detection.

Run alongside `ros2 launch carehome_navigation delivery_navigation.launch.py`
(care_home_blocked world, adaptive policy). This script stands in for the
mission controller (it grants DELIVERY readiness) and the request sender.

Scenario: an urgent Room 2 request (blocked by the doorway trolley) and a normal
Room 1 request. Expected behaviour of the whole stack:

1. Room 2 is dispatched first (higher priority).
2. The blockage detector reports BLOCKED for that attempt; after the policy's
   grace period the task manager cancels it and postpones Room 2.
3. Room 1 is dispatched after that postponement and is delivered.
4. Room 2 is never delivered (it is physically blocked); it ends FAILED once its
   attempts or time run out, or is still waiting when the check stops.
5. The detector never reports BLOCKED for the clear Room 1 attempt, the robot
   never touches the trolley and never gets inside Room 2.

With ``--scenario clear`` (care_home world, no trolley) it instead sends Room 3,
Room 2 and Room 1 and requires all three delivered, none cancelled or postponed
for blockage, and no BLOCKED run of 10 s or more (the task manager cancels only
after 20 s): the check for false alarms. Run it with a long request_timeout_s,
because the three deliveries are served one after another.

Simulator poses are used for evaluation only.
"""
import argparse
import json
import sys
import time
import uuid
from pathlib import Path

import rclpy
from ament_index_python.packages import get_package_share_directory
from carehome_interfaces.msg import (BlockageObservation, DecisionEvent, DeliveryRequest,
                                     DeliveryStatus, NavigationOwnership)
from carehome_interfaces.srv import SetDeliveryReadiness
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time

from carehome_navigation.blocked_door_check import BlockedDoorProbe
from carehome_navigation.room_goal import inside_room, load_fixture, obstacle_box
from carehome_simulation.robots import robot_names

TERMINAL = ('DELIVERED', 'FAILED', 'REJECTED', 'CANCELLED')


def durable_qos(depth):
    return QoSProfile(depth=depth, reliability=ReliabilityPolicy.RELIABLE,
                      durability=DurabilityPolicy.TRANSIENT_LOCAL)


class DeliveryProbe(BlockedDoorProbe):
    def __init__(self, fixture, blocked_room, box, prefix, robot=None):
        super().__init__('navigate_to_pose', fixture, blocked_room, box, robot)
        self.prefix = prefix
        self.ownership = None
        self.statuses = []            # (request_id, state, attempt_id, timestamp, reason)
        self.events = []              # core events for our requests
        self.observations = []        # detector output: (destination, attempt, status, timestamp)
        self.delivered_inside = {}    # room -> inside_room at the moment DELIVERED arrived
        self.create_subscription(NavigationOwnership, 'delivery/ownership', self._own, durable_qos(1))
        self.create_subscription(DeliveryStatus, 'delivery/status', self._status, durable_qos(100))
        self.create_subscription(DecisionEvent, 'delivery/events', self._event, durable_qos(100))
        self.create_subscription(BlockageObservation, 'delivery/blockage', self._observation, 100)
        self.requests = self.create_publisher(DeliveryRequest, 'delivery/requests', 100)
        self.readiness = self.create_client(SetDeliveryReadiness, 'delivery/set_readiness')

    def _own(self, message):
        self.ownership = message

    def _ours(self, request_id):
        return request_id.startswith(self.prefix)

    def _status(self, message):
        if not self._ours(message.request_id):
            return
        self.statuses.append((message.request_id, message.state, message.attempt_id,
                              message.timestamp, message.reason))
        if message.state == 'DELIVERED':
            room = message.destination_id
            self.delivered_inside[room] = (None if self.truth is None
                                           else inside_room(self.fixture, room, self.truth.x, self.truth.y))

    def _event(self, message):
        if message.source == 'task_manager' and self._ours(message.request_id):
            self.events.append({'type': message.event_type, 'request': message.request_id,
                                'attempt': message.attempt_id, 'sequence': message.sequence,
                                'time': round(message.timestamp, 1),
                                'details': json.loads(message.details_json or '{}')})

    def _observation(self, message):
        self.observations.append((message.destination_id, message.attempt_id, message.status,
                                  message.timestamp))

    def run_now(self):
        origin = Time.from_msg(self.ownership.clock_origin)
        return (self.get_clock().now().nanoseconds - origin.nanoseconds) / 1e9

    def state(self, room):
        states = [s[1] for s in self.statuses if s[0] == self.prefix + room]
        return states[-1] if states else None

    def first(self, event_type, room):
        for e in self.events:
            if e['type'] == event_type and e['request'] == self.prefix + room:
                return e
        return None


def longest_blocked_s(observations, room=None):
    """Longest run of consecutive BLOCKED observations within one attempt, in run seconds."""
    longest = 0.0
    by_attempt = {}
    for destination, attempt, status, stamp in observations:
        if room is None or destination == room:
            by_attempt.setdefault(attempt, []).append((stamp, status))
    for samples in by_attempt.values():
        run_start = None
        for stamp, status in sorted(samples):
            if status == 'BLOCKED':
                run_start = stamp if run_start is None else run_start
                longest = max(longest, stamp - run_start + 1.0)
            else:
                run_start = None
    return round(longest, 1)


def timeline(node):
    return [{k: e[k] for k in ('time', 'type', 'request')} for e in node.events
            if e['type'] in ('goal_submitted', 'blockage_detected', 'cancellation_requested',
                             'request_postponed', 'completion', 'failure', 'staff_alert')]


def detector_counts(node, rooms):
    return {r: {s: sum(1 for o in node.observations if o[0] == r and o[2] == s)
                for s in ('BLOCKED', 'PROGRESS', 'UNKNOWN')} for r in rooms}


# A clear delivery may show brief BLOCKED evidence (e.g. during Nav2's own
# recoveries); the task manager only cancels after 20 s of it. Anything close to
# that is treated as a false alarm.
MAX_CLEAR_BLOCKED_S = 10.0


def finish_clear(node, rooms, report, problems):
    """No false cancellations: every room delivered, nothing cancelled or postponed
    for blockage, and no BLOCKED run anywhere near the policy grace period."""
    failures = {e['request'][len(node.prefix):]: e['details'].get('reason')
                for e in node.events if e['type'] == 'failure'}
    report.update({
        'final_states': {r: node.state(r) for r in rooms},
        'state_history': {r: [s[1] for s in node.statuses if s[0] == node.prefix + r] for r in rooms},
        'delivery_order': [e['request'][len(node.prefix):] for e in node.events if e['type'] == 'completion'],
        'detector_counts': detector_counts(node, rooms),
        'longest_blocked_s': {r: longest_blocked_s(node.observations, r) for r in rooms},
        'blockage_detected_events': sum(1 for e in node.events if e['type'] == 'blockage_detected'),
        'failure_reasons': failures,
        'delivered_inside_room': node.delivered_inside,
        'timeline': timeline(node),
    })
    for r in rooms:
        if node.state(r) != 'DELIVERED':
            reason = failures.get(r)
            problems.append('%s ended %s, not DELIVERED%s' % (
                r, node.state(r), ' (request timeout, not a detector decision)'
                if reason == 'request_timeout' else ''))
        elif node.delivered_inside.get(r) is False:
            problems.append('robot was not inside %s when it was reported delivered' % r)
    blockage_cancels = [e for e in node.events if e['type'] == 'cancellation_requested'
                        and e['details'].get('reason') == 'persistent_blockage']
    if blockage_cancels:
        problems.append('task manager cancelled %d clear deliveries for blockage' % len(blockage_cancels))
    if any(e['type'] == 'request_postponed' for e in node.events):
        problems.append('a clear delivery was postponed')
    worst = max(report['longest_blocked_s'].values() or [0.0])
    if worst >= MAX_CLEAR_BLOCKED_S:
        problems.append('detector held BLOCKED for %.0f s on a clear route' % worst)
    report['problems'] = problems
    report['passed'] = not problems
    return report


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--scenario', default='blocked', choices=['blocked', 'clear'])
    parser.add_argument('--room', default='room_2', help='urgent room behind the trolley')
    parser.add_argument('--then-room', default='room_1', help='normal room with a clear route')
    parser.add_argument('--fixture', default=str(
        Path(get_package_share_directory('carehome_navigation')) / 'config/room_goals.json'))
    parser.add_argument('--robot', default=None, choices=robot_names(),
                        help='robot being simulated; its real body shape measures the trolley gap '
                             '(default: read from the running simulation)')
    parser.add_argument('--map-session-id', default='carehome-fresh-slam')
    parser.add_argument('--startup-timeout', type=float, default=180.0)
    parser.add_argument('--timeout', type=float, default=540.0,
                        help='wall seconds for the scenario after readiness is granted')
    args = parser.parse_args(argv if argv is not None else rclpy.utilities.remove_ros_args(sys.argv)[1:])

    fixture = load_fixture(args.fixture)
    box = obstacle_box(fixture, 'doorway_trolley')
    rclpy.init()
    prefix = 'e2e-%s-' % uuid.uuid4().hex[:8]
    node = DeliveryProbe(fixture, args.room, box, prefix, args.robot)
    blocked, clear = args.room, args.then_room
    if args.scenario == 'clear':
        plan = [('room_3', 3), ('room_2', 2), ('room_1', 1)]
    else:
        plan = [(blocked, 3), (clear, 2)]
    rooms = [room for room, _ in plan]
    report = {'check': 'delivery_blockage', 'scenario': args.scenario, 'requests': plan}
    problems = []
    try:
        node.wait_ready('navigate_to_pose', args.startup_timeout)
        report['robot_source'] = node.confirm_robot()
        report['robot'] = node.robot['name']
        node.spin_until(lambda: node.ownership is not None and node.readiness.service_is_ready()
                        and node.requests.get_subscription_count() > 0
                        and node.count_publishers('delivery/blockage') > 0,
                        args.startup_timeout, 'task manager and blockage detector')
        owner = node.ownership
        if owner.ready or not owner.quiescent:
            raise RuntimeError('use a fresh launch: delivery ownership is already granted')

        for room, priority in plan:
            message = DeliveryRequest()
            message.run_id = owner.run_id
            message.request_id = prefix + room
            message.destination_id = room
            message.priority = priority
            message.created_at = max(0.0, node.run_now() - 0.5)
            node.requests.publish(message)
        node.spin_until(lambda: all(node.first('request_accepted', r) for r in rooms),
                        30, 'request admission')

        grant = SetDeliveryReadiness.Request()
        g = grant.readiness
        g.run_id = owner.run_id
        g.timestamp = max(0.0, node.run_now() - 0.2)
        g.phase, g.owner, g.ready = 'DELIVERING', 'DELIVERY', True
        g.ownership_id = 'e2e-grant-' + uuid.uuid4().hex
        g.map_session_id = args.map_session_id
        g.reason = 'end-to-end blockage check; no exploration phase'
        future = node.readiness.call_async(grant)
        node.spin_until(future.done, 30, 'readiness grant')
        if not future.result().accepted:
            raise RuntimeError('readiness rejected: %s' % future.result().reason)
        started = time.monotonic()
        print(json.dumps({'event': 'readiness_granted', 'requests': rooms}), flush=True)

        def finished():
            if args.scenario == 'clear':
                return all(node.state(r) in TERMINAL for r in rooms)
            return node.state(clear) == 'DELIVERED' and node.state(blocked) in TERMINAL

        last_print = 0.0
        while not finished():
            if time.monotonic() - started > args.timeout:
                break
            rclpy.spin_once(node, timeout_sec=0.1)
            if time.monotonic() - last_print > 10:
                last_print = time.monotonic()
                print(json.dumps({'event': 'progress', 'elapsed_s': round(time.monotonic() - started),
                                  'states': {r: node.state(r) for r in rooms},
                                  'detector': node.observations[-1][:3] if node.observations else None}),
                      flush=True)
        report['elapsed_s'] = round(time.monotonic() - started, 1)
    except (TimeoutError, RuntimeError) as error:
        problems.append(str(error))
    except Exception as error:  # report it with whatever was observed, then re-raise
        problems.append('check crashed: %r' % (error,))
        crashed = error
    else:
        crashed = None
    try:
        if args.scenario == 'clear':
            finish_clear(node, rooms, report, problems)
        else:
            finish_blocked(node, blocked, clear, report, problems)
        print(json.dumps(report, sort_keys=True), flush=True)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    if crashed is not None:
        raise crashed
    return 0 if report['passed'] else 1


def finish_blocked(node, blocked, clear, report, problems):
    prefix = node.prefix
    ev = node.first
    submitted_blocked = ev('goal_submitted', blocked)
    postponed = ev('request_postponed', blocked)
    submitted_clear = ev('goal_submitted', clear)
    detected = ev('blockage_detected', blocked)
    blocked_attempts = {o[1] for o in node.observations if o[0] == blocked and o[2] == 'BLOCKED'}
    clear_blocked = [o for o in node.observations if o[0] == clear and o[2] == 'BLOCKED']
    cancels = [e['details'].get('reason') for e in node.events
               if e['type'] == 'cancellation_requested' and e['request'] == prefix + blocked]
    report.update({
        'final_states': {blocked: node.state(blocked), clear: node.state(clear)},
        'state_history': {room: [s[1] for s in node.statuses if s[0] == prefix + room]
                          for room in (blocked, clear)},
        'timeline': timeline(node),
        'cancel_reasons': cancels,
        'detector_counts': detector_counts(node, (blocked, clear)),
        'delivered_inside_room': node.delivered_inside,
        'safety': node.safety_summary(),
    })
    if submitted_blocked is None or (submitted_clear and submitted_clear['sequence'] < submitted_blocked['sequence']):
        problems.append('the urgent blocked room was not dispatched first')
    if not blocked_attempts:
        problems.append('detector never reported BLOCKED for %s' % blocked)
    if detected is None:
        problems.append('task manager never registered the blockage')
    if 'persistent_blockage' not in cancels:
        problems.append('task manager did not cancel %s for persistent blockage' % blocked)
    if postponed is None:
        problems.append('%s was never postponed' % blocked)
    if node.state(clear) != 'DELIVERED':
        problems.append('%s was not delivered' % clear)
    elif postponed and submitted_clear and submitted_clear['sequence'] < postponed['sequence']:
        problems.append('%s was dispatched before %s was postponed' % (clear, blocked))
    if node.delivered_inside.get(clear) is False:
        problems.append('robot was not inside %s when it was reported delivered' % clear)
    if 'DELIVERED' in report['state_history'][blocked]:
        problems.append('%s was reported delivered although it is blocked' % blocked)
    if clear_blocked:
        problems.append('detector reported BLOCKED %d times on the clear route to %s'
                        % (len(clear_blocked), clear))
    safety = report['safety']
    if safety['ground_truth_samples'] == 0:
        problems.append('no simulator pose received, so trolley clearance was not measured')
    elif safety['min_clearance_to_trolley_m'] <= 0.0:
        problems.append('robot footprint touched the trolley')
    if safety['entered_blocked_room']:
        problems.append('robot got inside the blocked room')
    report['problems'] = problems
    report['passed'] = not problems
    return report

if __name__ == '__main__':
    sys.exit(main())
