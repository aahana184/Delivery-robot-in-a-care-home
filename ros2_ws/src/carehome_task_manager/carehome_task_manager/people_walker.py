"""Moves the S2 people along the corridor in Gazebo (world care_home_people).

delivery_navigation.launch.py starts it with world:=care_home_people, so it runs
in the simulator's GZ_PARTITION and ROS domain. Run with use_sim_time:=true.

The people stand at their start points until delivery readiness is granted,
then walk on simulation time, so both legs of a pair see the same motion relative
to the grant. One gz-transport connection moves both people with a single
set_pose_vector request every 0.1 simulated seconds. A person waits while the
robot is just ahead of them instead of walking through it.

If summary_file is set, a JSON summary is rewritten every 2 s and at exit: whether
the people were placed, failed updates, waits, and the closest robot-to-person
distance (centre to centre, and minus the person radius and the robot's
circumscribed radius).
"""
import json
import sys
import time
from pathlib import Path

import rclpy
from carehome_interfaces.msg import DecisionEvent, NavigationOwnership
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from tf2_msgs.msg import TFMessage

from carehome_task_manager.people_motion import (PERSON_RADIUS, WALKERS, Z, centre_distance,
                                                 position_at, robot_in_the_way)
from carehome_task_manager.request_schedule import GrantTracker

UPDATE_PERIOD_S = 0.1
SUMMARY_PERIOD_S = 2.0
PLACE_WARN_S = 30.0
ROBOT_FRAME = 'carehome_robot'
GRANT_EVENT_WAIT_S = 2.0


def durable_qos(depth):
    return QoSProfile(depth=depth, reliability=ReliabilityPolicy.RELIABLE,
                      durability=DurabilityPolicy.TRANSIENT_LOCAL)


def pose_request(poses):
    """gz.msgs.Pose_V moving each (name, x, y) to height Z, upright."""
    from gz.msgs10.pose_v_pb2 import Pose_V
    request = Pose_V()
    for name, x, y in poses:
        pose = request.pose.add()
        pose.name = name
        pose.position.x, pose.position.y, pose.position.z = x, y, Z
        pose.orientation.w = 1.0
    return request


class PeopleWalker(Node):
    def __init__(self):
        super().__init__('people_walker')
        if not self.get_parameter('use_sim_time').value:
            raise ValueError('run with use_sim_time:=true so the people move on simulation time')
        self.world = self.declare_parameter('gz_world', 'carehome').value
        self.robot_radius = float(self.declare_parameter('robot_radius_m', 0.39).value)
        summary = self.declare_parameter('summary_file', '').value
        self.summary_file = Path(summary) if summary else None

        from gz.msgs10.boolean_pb2 import Boolean
        from gz.msgs10.pose_v_pb2 import Pose_V
        from gz.transport13 import Node as GzNode
        self.gz = GzNode()
        self.types = (Pose_V, Boolean)
        self.service = f'/world/{self.world}/set_pose_vector'

        self.grants = GrantTracker()
        self.ownership = None
        self.ready_seen_at = None
        self.walking_since = None
        self.last_t = None
        self.progress = {w.name: 0.0 for w in WALKERS}
        self.waiting = {w.name: False for w in WALKERS}
        self.robot = None
        self.started = time.monotonic()
        self.stats = dict(placed=False, updates_sent=0, updates_failed=0, last_error=None,
                          updates_while_walking=0, failed_while_walking=0,
                          waits=0, waited_s=0.0, closest_centre_m=None, closest_clearance_m=None,
                          closest_at_run_s=None, closest_person=None)
        self.warned = set()
        self.next_summary = 0.0

        self.create_subscription(NavigationOwnership, 'delivery/ownership', self._on_ownership, durable_qos(1))
        self.create_subscription(DecisionEvent, 'delivery/events', self._on_event, durable_qos(100))
        self.create_subscription(TFMessage, '/simulation/ground_truth', self._on_truth, 10)
        self.create_timer(UPDATE_PERIOD_S, self._tick)
        self.get_logger().info(
            f'{len(WALKERS)} people in world {self.world} wait at their start points until '
            f'delivery readiness is granted (robot radius {self.robot_radius:.2f} m)')

    def _on_ownership(self, message):
        if self.ownership is not None and message.run_id != self.ownership.run_id:
            self.get_logger().warning(f'run changed to {message.run_id}; people go back to their start points')
            self.walking_since = self.last_t = self.ready_seen_at = None
            self.progress = {w.name: 0.0 for w in WALKERS}
        self.ownership = message

    def _on_event(self, message):
        if message.source != 'task_manager' or message.event_type != 'ownership_changed':
            return
        details = json.loads(message.details_json or '{}')
        if details.get('ready') and details.get('ownership_id'):
            self.grants.record(message.run_id, details['ownership_id'], message.timestamp)

    def _on_truth(self, message):
        for transform in message.transforms:
            if transform.child_frame_id == ROBOT_FRAME:
                self.robot = (transform.transform.translation.x, transform.transform.translation.y)

    def run_now(self):
        origin = Time.from_msg(self.ownership.clock_origin)
        return (self.get_clock().now().nanoseconds - origin.nanoseconds) / 1e9

    def _grant_time(self, now):
        """Run time at which the people start walking, or None while not granted."""
        owner = self.ownership
        if owner is None or not owner.ready:
            self.ready_seen_at = None
            return None
        granted = self.grants.time_of(owner.run_id, owner.ownership_id)
        if granted is not None:
            return granted
        if self.ready_seen_at is None:
            self.ready_seen_at = now
        if now - self.ready_seen_at < GRANT_EVENT_WAIT_S:
            return None
        return owner.timestamp

    def _send(self, poses):
        try:
            ok, reply = self.gz.request(self.service, pose_request(poses), *self.types, 1000)
            ok = ok and reply.data
            error = None if ok else 'Gazebo refused or did not answer set_pose_vector'
        except Exception as exc:  # keep moving the people; report it instead
            ok, error = False, repr(exc)
        self.stats['updates_sent'] += 1
        if self.walking_since is not None:
            self.stats['updates_while_walking'] += 1
        if not ok:
            self.stats['updates_failed'] += 1
            if self.walking_since is not None:
                self.stats['failed_while_walking'] += 1
            self.stats['last_error'] = error
            if self.stats['updates_failed'] in (1, 10) or self.stats['updates_failed'] % 100 == 0:
                self.get_logger().warning(f'people update failed ({self.stats["updates_failed"]} so far): {error}')
        return ok

    def _tick(self):
        now = self.run_now() if self.ownership is not None else None
        if now is not None and self.walking_since is None:
            start = self._grant_time(now)
            if start is not None:
                self.walking_since, self.last_t = start, start
                self.get_logger().info(f'readiness granted at run time {start:.1f} s; people start walking')
        if self.walking_since is not None:
            dt = max(0.0, now - self.last_t)
            self.last_t = now
            for walker in WALKERS:
                blocked = robot_in_the_way(walker, self.progress[walker.name], self.robot, self.robot_radius)
                if blocked:
                    self.stats['waited_s'] += dt
                    if not self.waiting[walker.name]:
                        self.stats['waits'] += 1
                else:
                    self.progress[walker.name] += dt
                self.waiting[walker.name] = blocked
        poses = [(w.name, *position_at(w, self.progress[w.name])) for w in WALKERS]
        if self._send(poses):
            self.stats['placed'] = True
        elif not self.stats['placed'] and time.monotonic() - self.started > PLACE_WARN_S \
                and 'place' not in self.warned:
            self.warned.add('place')
            self.get_logger().error(
                f'could not move the people for {PLACE_WARN_S:.0f} s: {self.stats["last_error"]}. '
                f'Is Gazebo running world care_home_people as "{self.world}" in this GZ_PARTITION?')
        if self.walking_since is not None and self.robot is not None:
            for name, x, y in poses:
                distance = centre_distance(self.robot, (x, y))
                best = self.stats['closest_centre_m']
                if best is None or distance < best:
                    self.stats.update(closest_centre_m=round(distance, 3),
                                      closest_clearance_m=round(distance - PERSON_RADIUS - self.robot_radius, 3),
                                      closest_at_run_s=round(now, 2), closest_person=name)
        if time.monotonic() >= self.next_summary:
            self.next_summary = time.monotonic() + SUMMARY_PERIOD_S
            self.write_summary()

    def summary(self):
        return dict(
            world=self.world, run_id=self.ownership.run_id if self.ownership else None,
            walking_since_run_s=self.walking_since, robot_radius_m=self.robot_radius,
            person_radius_m=PERSON_RADIUS, update_period_s=UPDATE_PERIOD_S,
            walkers=[dict(name=w.name, x=w.x, y_start=w.y_start, y_end=w.y_end,
                          speed=w.speed, offset_s=w.offset_s) for w in WALKERS],
            **{key: round(value, 2) if key == 'waited_s' else value for key, value in self.stats.items()})

    def write_summary(self):
        if self.summary_file is None:
            return
        try:
            temporary = self.summary_file.with_suffix('.tmp')
            temporary.write_text(json.dumps(self.summary(), indent=2), encoding='utf-8')
            temporary.replace(self.summary_file)
        except OSError as error:
            if 'summary' not in self.warned:
                self.warned.add('summary')
                self.get_logger().error(f'cannot write {self.summary_file}: {error}')


def main(args=None):
    rclpy.init(args=args)
    node = None
    code = 0
    try:
        node = PeopleWalker()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except (ValueError, ImportError) as error:
        print(f'people_walker: {error}', file=sys.stderr)
        code = 2
    finally:
        if node is not None:
            node.write_summary()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return code


if __name__ == '__main__':
    sys.exit(main())
