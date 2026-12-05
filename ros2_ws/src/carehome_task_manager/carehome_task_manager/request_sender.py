"""Request sender: publishes a scenario's delivery requests on schedule.

Run with use_sim_time:=true. Waits for delivery readiness, then publishes each
request send_at_s after the grant. Scenarios are normally run through the
experiment runner (experiments/ros_pair.py), which grants readiness, applies the
scenario's request_timeout_s to the task manager and starts this node.
"""
import json
import sys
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
from carehome_task_manager.world_events import remove_model

GRANT_EVENT_WAIT_S = 2.0
PUBLISH_MARGIN_S = 0.5
LATE_START_WARN_S = 2.0
ACK_WAIT_S = 5.0
TROLLEY_ATTEMPTS = 3
TROLLEY_RETRY_S = 5.0


def durable_qos(depth):
    return QoSProfile(depth=depth, reliability=ReliabilityPolicy.RELIABLE,
                      durability=DurabilityPolicy.TRANSIENT_LOCAL)


def resolve_scenario_path(scenario, scenario_file):
    if scenario_file:
        path = Path(scenario_file)
    elif scenario:
        share = Path(get_package_share_directory('carehome_task_manager'))
        path = share / 'config' / 'scenarios' / f'{scenario}.json'
    else:
        raise ValueError('set the "scenario" or "scenario_file" parameter')
    if not path.is_file():
        raise ValueError(f'scenario file not found: {path}')
    return path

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
        allow_pending = self.declare_parameter('allow_pending', False).value
        require_sim_time = self.declare_parameter('require_sim_time', True).value
        if require_sim_time and not self.get_parameter('use_sim_time').value:
            raise RuntimeError('run with use_sim_time:=true so request times match the '
                               'simulation clock (require_sim_time:=false for wall-clock mocks)')
        self.gz_world = self.declare_parameter('gz_world', 'carehome').value
        self.trolley_model = self.declare_parameter('trolley_model', 'doorway_trolley').value

        path = resolve_scenario_path(scenario, scenario_file)
        self.scenario = load_scenario(path, known_destinations(destinations_file))
        pending = self.scenario.metadata.get('pending')
        if pending and not allow_pending:
            raise RuntimeError(f'scenario {self.scenario.name} is PENDING: {pending} '
                               '(set allow_pending:=true to run it anyway)')
        self.schedule = RequestSchedule(self.scenario.requests)
        self.grants = GrantTracker()
        self.ownership = None
        self.last_now = None
        self.ready_since = None
        self.finished = False
        self.finished_at = None
        self.logged = set()
        self.our_ids = {r.request_id for r in self.scenario.requests}
        self.acknowledged = set()
        self.rejected = set()
        self.clear_after = self.scenario.metadata.get('trolley_clear_after_s')
        self.trolley_cleared = False
        self.trolley_failed = False
        self.trolley_attempts = 0
        self.trolley_retry_at = None
        self.trolley_remove_state = {}
        self.trolley_removed_at = None
        self.fatal = None
        self.published = set()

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
            f'world {self.scenario.metadata.get("world", "unspecified")}, '
            f'request_timeout_s {self.scenario.metadata.get("request_timeout_s", "unspecified")} '
            '(check these match the launched world and task manager); waiting for delivery readiness')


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
        if self.ownership is None or message.run_id != self.ownership.run_id:
            return
        if message.request_id not in self.published:
            return
        self.acknowledged.add(message.request_id)
        if message.state == 'ADMISSION_REJECTED':
            self.rejected.add(message.request_id)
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
        self.finished_at = None
        self.logged.clear()
        self.acknowledged.clear()
        self.rejected.clear()
        self.published.clear()
        self.trolley_cleared = False
        self.trolley_failed = False
        self.trolley_attempts = 0
        self.trolley_retry_at = None
        self.trolley_remove_state = {}
        self.trolley_removed_at = None
        self.fatal = None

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
            if self.clear_after is not None:
                message = (f'no grant event for {owner.ownership_id}; refusing to start '
                            f'{self.scenario.name}, because the trolley removal must count from '
                            'the grant itself. Start the sender before readiness is granted.')
                self._log_once(('no_grant_event', owner.ownership_id), message)
                if self.exit_when_done:
                    self.fatal = message
                return False
            granted_at = owner.timestamp
            self.get_logger().warning(
                f'no grant event for {owner.ownership_id}; anchoring to ownership '
                f'timestamp {granted_at:.1f} s, which may be later than the grant')
        late_by = now - granted_at
        if late_by > LATE_START_WARN_S and any(r.send_at_s > 0 for r in self.scenario.requests):
            self.get_logger().warning(
                f'started {late_by:.1f} s after the grant: delayed requests will be sent '
                'immediately, so this run does not follow the scenario timing')
        self.grants.use(owner.run_id, owner.ownership_id)
        self.schedule.start(granted_at)
        self.get_logger().info(
            f'grant {owner.ownership_id} for run {owner.run_id} made at run time '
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
        if not self.schedule.started and not self._start(now):
            return
        self._clear_trolley_if_due(now)
        if self.finished:
            return
        if self.publisher.get_subscription_count() == 0:
            self._log_once('subscriber', 'no subscriber on delivery/requests yet; holding requests')
            return
        for request in self.schedule.due(now - PUBLISH_MARGIN_S):
            self._publish(request, now)
        if self.schedule.done:
            self.finished = True
            self.finished_at = time.monotonic()
            self.get_logger().info(f'all {len(self.scenario.requests)} requests sent')

    def _clear_trolley_if_due(self, now):
        if self.clear_after is None or self.trolley_cleared:
            return
        if now < self.schedule.started_at + self.clear_after:
            return
        if self.trolley_retry_at is not None and now < self.trolley_retry_at:
            return
        self.trolley_attempts += 1
        state = self.trolley_remove_state
        calls_before, seen_before = state.get('accepted_calls', 0), state.get('seen_present', 0)
        ok, detail = remove_model(self.gz_world, self.trolley_model, state)
        if state.get('seen_present', 0) > seen_before:
            self.trolley_removed_at = None  # still there: no earlier call removed it
        if state.get('accepted_calls', 0) > calls_before:
            # Gazebo accepted a remove call in this attempt. If the trolley is
            # confirmed gone now, or found already gone on a later attempt that
            # still saw no trolley, it went at about this time.
            self.trolley_removed_at = now
        if ok:
            self.trolley_cleared = True
            removed_at = self.trolley_removed_at if self.trolley_removed_at is not None else now
            self.get_logger().info(
                f'removed {self.trolley_model} from world {self.gz_world} at run time {removed_at:.1f} s '
                f'({removed_at - self.schedule.started_at:.0f} s after the grant)')
            return
        if self.trolley_attempts < TROLLEY_ATTEMPTS:
            self.trolley_retry_at = now + TROLLEY_RETRY_S
            self.get_logger().warning(
                f'removal attempt {self.trolley_attempts} of {TROLLEY_ATTEMPTS} failed: {detail}; '
                f'retrying in {TROLLEY_RETRY_S:.0f} s')
            return
        self.trolley_cleared = True
        self.trolley_failed = True
        self.get_logger().error(
            f'could not remove {self.trolley_model} from world {self.gz_world} after '
            f'{TROLLEY_ATTEMPTS} attempts: {detail}')

    def _publish(self, request, now):
        message = DeliveryRequest()
        message.run_id = self.ownership.run_id
        message.request_id = request.request_id
        message.destination_id = request.destination_id
        message.priority = request.priority
        message.created_at = max(0.0, self.schedule.send_time(request))
        self.publisher.publish(message)
        self.published.add(request.request_id)
        self.get_logger().info(
            f'sent {request.request_id}: {request.destination_id}, priority {request.priority}, '
            f'schedule created_at {message.created_at:.1f} s, published at {now:.1f} s')

    def ready_to_exit(self):
        if not self.finished:
            return False
        if self.clear_after is not None and not self.trolley_cleared:
            return False
        if self.our_ids <= self.acknowledged:
            return True
        return time.monotonic() - self.finished_at >= ACK_WAIT_S

    def outcome(self):
        if self.rejected:
            self.get_logger().error(f'rejected by the task manager: {sorted(self.rejected)}')
            return 1
        missing = self.our_ids - self.acknowledged
        if missing:
            self.get_logger().error(f'no reply from the task manager for: {sorted(missing)}')
            return 1
        if self.trolley_failed:
            return 1
        return 0


def main(args=None):
    rclpy.init(args=args)
    node = None
    code = 0
    try:
        node = RequestSender()
        while rclpy.ok() and not (node.exit_when_done and (node.ready_to_exit() or node.fatal)):
            rclpy.spin_once(node, timeout_sec=0.1)
        if node.exit_when_done:
            code = 2 if node.fatal else node.outcome()
    except (ValueError, RuntimeError, OSError) as error:
        print(f'request_sender: {error}', file=sys.stderr)
        code = 2
    except (KeyboardInterrupt, ExternalShutdownException):
        if node is not None and node.exit_when_done and not node.ready_to_exit():
            code = 3
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    sys.exit(code)


if __name__ == '__main__':
    main()
