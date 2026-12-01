"""ROS node: progress-based blockage evidence for the delivery task manager.

Inputs (all published by carehome_task_manager):
  delivery/ownership  NavigationOwnership  run ID, grant ID, readiness, clock origin
  delivery/status     DeliveryStatus       which attempt is ACTIVE and to which room
  delivery/events     DecisionEvent        navigation_feedback: distance remaining, pose
Output:
  delivery/blockage   BlockageObservation  BLOCKED / PROGRESS / UNKNOWN, about once a second

Timestamps are run-clock seconds relative to NavigationOwnership.clock_origin, as
the task manager expects. Run with use_sim_time:=true in simulation.
"""
import json
import sys
import signal

import rclpy
from carehome_interfaces.msg import (BlockageObservation, DecisionEvent, DeliveryStatus,
                                     NavigationOwnership)
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from rclpy.signals import SignalHandlerOptions

from carehome_navigation.blockage_detector import BlockageDetector, DetectorConfig


def durable_qos(depth):
    # Matches the task manager's publishers so late starts still receive history.
    return QoSProfile(depth=depth, reliability=ReliabilityPolicy.RELIABLE,
                      durability=DurabilityPolicy.TRANSIENT_LOCAL)


def load_goals(filename):
    """Map-frame (x, y) per destination from a task-manager destinations file
    ("destinations") or this package's room_goals.json ("rooms")."""
    if not filename:
        return {}
    with open(filename) as stream:
        data = json.load(stream)
    if data.get('frame_id', 'map') != 'map':
        raise ValueError('destination poses must be in the map frame')
    entries = data.get('destinations') or data.get('rooms') or {}
    return {label: (float(pose['x']), float(pose['y'])) for label, pose in entries.items()}


class BlockageDetectorNode(Node):
    def __init__(self):
        super().__init__('blockage_detector')
        defaults = DetectorConfig()
        config = DetectorConfig(**{
            name: float(self.declare_parameter(name, getattr(defaults, name)).value)
            for name in ('period_s', 'validity_s', 'no_progress_s', 'progress_epsilon_m',
                         'stale_feedback_s', 'detour_ratio', 'detour_margin_m', 'near_m',
                         'retreat_m', 'clock_margin_s')})
        source = self.declare_parameter('source', 'progress_detector').value
        self.destinations_file = self.declare_parameter('destinations_file', '').value
        self.watch_destinations = self.declare_parameter('watch_destinations', False).value
        try:
            goals = load_goals(self.destinations_file)
        except FileNotFoundError:
            if not self.watch_destinations:
                raise
            goals = {}
        self.detector = BlockageDetector(config, source=source, goals=goals)
        self.origin = None
        self.counts = {}
        self.create_subscription(NavigationOwnership, 'delivery/ownership', self._ownership,
                                 durable_qos(1))
        self.create_subscription(DeliveryStatus, 'delivery/status', self._status, durable_qos(100))
        self.create_subscription(DecisionEvent, 'delivery/events', self._event, durable_qos(100))
        self.publisher = self.create_publisher(BlockageObservation, 'delivery/blockage', 100)
        self.create_timer(config.period_s, self._tick)
        self.get_logger().info('blockage detector ready: %s; straight-line goals for %s' % (
            config, sorted(goals) or 'none (route distance only)'))

    def _ownership(self, message):
        self.origin = Time.from_msg(message.clock_origin)
        self.detector.on_ownership(message.run_id, message.ownership_id, message.ready)

    def _status(self, message):
        self.detector.on_status(message.run_id, message.request_id, message.destination_id,
                                message.state, message.attempt_id, message.timestamp)

    def _event(self, message):
        if message.event_type != 'navigation_feedback':
            return
        try:
            details = json.loads(message.details_json)
        except ValueError:
            return
        pose = details.get('current_pose') or {}
        position = None
        if pose.get('frame_id') == 'map' and 'x' in pose and 'y' in pose:
            position = (pose['x'], pose['y'])
        self.detector.on_feedback(message.run_id, message.attempt_id, message.timestamp,
                                  details.get('distance_remaining'), position)

    def _tick(self):
        if self.watch_destinations:
            try:
                self.detector.goals = load_goals(self.destinations_file)
            except (OSError, ValueError, TypeError, KeyError):
                pass  # readiness controller validates the same file before grants
        if self.origin is None:
            return
        now = (self.get_clock().now().nanoseconds - self.origin.nanoseconds) / 1e9
        if now < 0:
            return
        previous = self.detector.last_status
        observation = self.detector.tick(now)
        if observation is None:
            return
        message = BlockageObservation()
        for field in ('run_id', 'attempt_id', 'ownership_id', 'destination_id', 'observation_id',
                      'source', 'status'):
            setattr(message, field, observation[field])
        message.timestamp = float(observation['timestamp'])
        message.valid_until = float(observation['valid_until'])
        self.publisher.publish(message)
        self.counts[observation['status']] = self.counts.get(observation['status'], 0) + 1
        if observation['status'] != previous:
            self.get_logger().info('%s %s (%s): %s' % (
                observation['destination_id'], observation['status'], observation['attempt_id'],
                observation['reason']))


def main(args=None):
    # Stop taking callbacks before shutting down their ROS handles/context.
    # Default signal handlers can invalidate a subscription during take_message.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    stopping = False
    def stop(_signum, _frame):
        nonlocal stopping
        stopping = True
    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    node = BlockageDetectorNode()
    try:
        while rclpy.ok() and not stopping:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        node.get_logger().info('observations published: %s' % node.counts)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    sys.exit(main())
