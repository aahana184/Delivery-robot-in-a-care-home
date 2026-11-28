"""Request sender: publishes a scenario's delivery requests on schedule."""
import json
import time
from pathlib import Path

import rclpy
from ament_index_python.packages import get_package_share_directory
from carehome_interfaces.msg import (DecisionEvent, DeliveryRequest, DeliveryStatus, 
                                     NavigationOwnership)

from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time

from carehome_task_manager.request_schedule import GrantTracker, RequestSchedule, load_scenario

GRANT_EVENT_WAIT_S = 2.0
PUBLISH_MARGIN_S = 0.5


def durable_qos(depth):
    return QoSProfile(depth=depth, reliability=ReliabilityPolicy.RELIABLE,
                      durability=DurabilityPolicy.TRANSIENT_LOCAL)


def resolve_scenario_path(scenario,scenario_file):
    if scenario_file:
        return Path(scenario_file)
    if not scenario:
        raise ValueError('set the "scenario" or "scenario_file" parameter')
    share = Path(get_package_share_directory('carehome_task_manager'))
    return share / 'config' / 'scenarios' / f'{scenario}.json'


def known_destinations(destinations_file):
    if not destinations_file:
        return None
    data = json.loads(Path(destinations_file).read_text())
    return set(data.get('destinations', {}))


class RequestSender(Node):
    def __init__(self):
        super().__init__('request_sender')
        scenario = self.declare_parameter('scenario', '').value
        scenario_file = self.declare_parameter('scenario_file', '').value
        destinations_file = self.declare_parameter('destinations_file', '').value
        self.exit_when_done = self.declare_parameter('exit_when_done', False).value

        path = resolve_scenario_path(scenario, scenario_file)
        self.scenario = load_scenario(path, known_destinations(destinations_file))
        self.schedule = RequestSchedule(self.scenario.requests)
        self.grants = GrantTracker()
        self.ownership = None
        self.last_now = None
        self.ready_since = None
        self.finished = False
        self.logged = set()

        self.publisher = self.create_publisher(DeliveryRequest, 'delivery/requests', 100)
        self.create_subscription(NavigationOwnership, 'delivery/ownership', 
                                 self._on_ownership, durable_qos(1))
        self.create_subscription(DecisionEvent, 'delivery/events',
                                 self._on_event, durable_qos(100))
        self.create_subscription(DeliveryStatus, 'delivery/status',
                                 self._on_status, durable_qos(100))
        self.our_ids = {r.request_id for r in self.scenario.requests}
        self.create_timer(0.1, self._tick)
        self.get_logger().info(
            f'scenario {self.scenario.name}: {len(self.scenario.requests)} requests from {path}; '
            'waiting for delivery readiness')
        pending = self.scenario.metadata.get('pending')
        if pending:
            self.get_logger().warning(f'scenario {self.scenario.name} is PENDING: {pending}')

    @staticmethod
    def run_identity(message):
        origin = message.clock_origin
        return (message.run_id, origin.sec, origin.nanosec)

    def _log_once(self, key, text):
        if key not in self.logged:
            self.logged.add(key)
            self.get_logger().warning(text)

    def _on_ownership(self, message):
        if self.ownership is not None and \
                self.run_identity(message) != self.run_identity(self.ownership):
            self._restart(f'run changed to {message.run_id}')
        self.ownership = message

    def _on_event(self, message):
        if message.source != 'task_manager' or message.event_type != 'ownership_changed':
            return
        details = json.loads(message.details_json or '{}')
        if details.get('ready') and details.get('ownership_id'):
            self.grants.record(message.run_id, details['ownership_id'], message.timestamp)

    def _on_status(self, message):
        if message.request_id not in self.our_ids:
            return
        if message.state == 'ADMISSION_REJECTED':
            self.get_logger().error(
                f'task manager REJECTED {message.request_id}: {message.reason}')
        elif message.state in ('DELIVERED', 'FAILED', 'CANCELLED'):
            self.get_logger().info(
                f'{message.request_id} finished: {message.state} ({message.reason})')
            
    def _restart(self, reason):
        self.get_logger().warning(f'{reason}; discarding the current schedule')
        self.schedule.reset()
        self.last_now = None
        self.ready_since = None
        self.finished = False
        self.logged.clear()

    def run_now(self):
        origin = Time.from_msg(self.ownership.clock_origin)
        return (self.get_clock().now().nanoseconds - origin.nanoseconds) / 1e9

    def _start(self, now):
        owner = self.ownership
        if not owner.ready or owner.timestamp > now:
            self.ready_since = None
            return False
        if self.grants.used(owner.run_id, owner.ownership_id):
            self._log_once(('used', owner.ownership_id),
                            f'grant {owner.ownership_id} was already used; waiting for a new grant')
            return False
        granted_at = self.grants.time_of(owner.run_id, owner.ownership_id)
        if granted_at is None:
            if self.ready_since is None:
                self.ready_since = time.monotonic()
            if time.monotonic() - self.ready_since < GRANT_EVENT_WAIT_S:
                return False
            granted_at = owner.timestamp
            self.get_logger().warning(
                f'no grant event for {owner.ownership_id}; anchoring to ownership'
                f'timestamp {granted_at:.1f} s, which may be later than the grant')
        self.grants.use(owner.run_id, owner.ownership_id)
        self.schedule.start(granted_at)
        self.get_logger().info(
            f'grant {owner.ownership_id} for ru {owner.run_id} made at run time '
            f'{granted_at:.1f} s; starting schedule')
        return True
        
    def _tick(self):
        if self.ownership is None:
            return
        now = self.run_now()
        if self.last_now is not None and now < self.last_now:
            self._restart(f'clock went back from {self.last_now:.1f} s to {now:.1f} s')
            self.grants.forget_after(now)
            self.ownership = None
            return
        self.last_now = now
        if self.finished:
            return
        if not self.schedule.started and not self._start(now):
            return
        if self.publisher.get_subscription_count() == 0:
            self._log_once('subscriber', 'no subscriber on delivery/requests yet; holding requests')
            return
        for request in self.schedule.due(now - PUBLISH_MARGIN_S):
            self._publish(request, now)
        if self.schedule.done:
            self.finished = True
            self.get_logger().info(f'all {len(self.scenario.requests)} requests sent')

    def _publish(self, request, now):
        message = DeliveryRequest()
        message.run_id = self.ownership.run_id
        message.request_id = request.request_id
        message.destination_id = request.destination_id
        message.priority = request.priority
        message.created_at = max(0.0, self.schedule.send_time(request))
        self.publisher.publish(message)
        self.get_logger().info(
            f'sent {request.request_id}: {request.destination_id}, priority {request.priority}, '
            f'schedule created at {message.created_at:.1f} s, published at {now:.1f} s')

        
def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = RequestSender()
        while rclpy.ok() and not (node.exit_when_done and node.finished):
            rclpy.spin_once(node, timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
