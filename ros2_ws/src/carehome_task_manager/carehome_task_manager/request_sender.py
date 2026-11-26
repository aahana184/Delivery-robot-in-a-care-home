"""Request sender: publishes a scenario's delivery requests on schedule."""
import json
from pathlib import Path

import rclpy
from ament_index_python.packages import get_package_share_directory
from carehome_interfaces.msg import DeliveryRequest, NavigationOwnership
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time

from carehome_task_manager.request_schedule import RequestSchedule, load_scenario


def ownership_qos():
    return QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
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
        self.ownership = None
        self.active_run = None
        self.last_now = None
        self.finished = False

        self.publisher = self.create_publisher(DeliveryRequest, 'delivery/requests', 100)
        self.create_subscription(NavigationOwnership, 'delivery/ownership', 
                                 self._on_ownership, ownership_qos())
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

    def _on_ownership(self, message):
        if self.active_run is not None and self.run_identity(message) != self.active_run:
            self._restart(f'run changed to {message.run_id}')
        self.ownership = message

    def _restart(self, reason):
        self.get_logger().warning(f'{reason}; discarding the current schedule')
        self.schedule.reset()
        self.active_run = None
        self.last_now = None
        self.finished = False

    def run_now(self):
        origin = Time.from_msg(self.ownership.clock_origin)
        return (self.get_clock().now().nanoseconds - origin.nanoseconds) / 1e9

    def _tick(self):
        if self.ownership is None:
            return
        now = self.run_now()
        if self.last_now is not None and now < self.last_now:
            self._restart(f'clock went back from {self.last_now:.1f} s to {now:.1f} s')
            self.ownership = None
            return
        self.last_now = now
        if self.finished:
            return
        if not self.schedule.started:
            if not self.ownership.ready:
                return
            self.schedule.start(self.ownership.timestamp)
            self.active_run = self.run_identity(self.ownership)
            self.get_logger().info(
                f'readiness granted for run {self.ownership.run_id} at run time '
                f'{self.schedule.started_at:.1f} s; starting schedule')
        for request in self.schedule.due(now):
            self._publish(request)
        if self.schedule.done:
            self.finished = True
            self.get_logger().info(f'all {len(self.scenario.requests)} requests sent')

    def _publish(self, request):
        message = DeliveryRequest()
        message.run_id = self.ownership.run_id
        message.request_id = request.request_id
        message.destination_id = request.destination_id
        message.priority = request.priority
        message.created_at = max(0.0, self.schedule.send_time(request))
        self.publisher.publish(message)
        self.get_logger().info(
            f'sent {request.request_id}: {request.destination_id}, priority {request.priority}, '
            f'created at {message.created_at:.1f} s')

        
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
