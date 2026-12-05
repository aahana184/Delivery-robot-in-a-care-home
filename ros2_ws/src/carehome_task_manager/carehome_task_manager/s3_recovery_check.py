"""S3 recovery check: passes only if Room 2 is delivered after the trolley is removed.

Observes a running S3 delivery; it sends no requests and grants nothing. Start it
before readiness is granted: the grant time comes from the task manager's event
history, which keeps only the latest 100 events and is soon filled by navigation
feedback, so a check started late can miss the grant and report a failure.

It waits until every scenario request has a final state, prints a JSON report
and exits 0 (passed), 1 (failed) or 2 (configuration error, or the check itself
stopped with an error). The main time limit is run-clock (simulation) time: the
grant time + the scenario's request_timeout_s + a 60 s margin, judged by the
latest status or ownership time seen. This stays right when the simulation runs
slower than real time. timeout_s (wall-clock seconds) is a stall timer: it counts
the wall-clock time since the run clock last moved forward (the task manager
publishes ownership every run-clock second), so it only ends the check when no
new simulation time has arrived for that long. The wait for readiness and for
mission exploration is covered too, and a slow but running simulation is never
cut off.

Parameters: scenario (default s3) names the scenario file to check against. Any
scenario with a trolley_clear_after_s value works, so use scenario:=s3_60 or
scenario:=s3_300 for the runs with the trolley removed after 60 s or 300 s; the
removal time, the requests and request_timeout_s are all read from that file.
scenario_file gives the file's path directly instead. blocked_room (default
room_2) is the room behind the trolley.
"""
import json
import sys
import time
from pathlib import Path

import rclpy
from ament_index_python.packages import get_package_share_directory
from carehome_interfaces.msg import DecisionEvent, DeliveryStatus, NavigationOwnership
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

from carehome_task_manager.recovery import (RUN_LIMIT_MARGIN_S, all_finished, evaluate,
                                            past_run_limit, run_time_limit)
from carehome_task_manager.request_schedule import load_scenario


def durable_qos(depth):
    return QoSProfile(depth=depth, reliability=ReliabilityPolicy.RELIABLE,
                      durability=DurabilityPolicy.TRANSIENT_LOCAL)


def scenario_path(scenario, scenario_file):
    if scenario_file:
        path = Path(scenario_file)
    else:
        share = Path(get_package_share_directory('carehome_task_manager'))
        path = share / 'config' / 'scenarios' / f'{scenario}.json'
    if not path.is_file():
        raise ValueError(f'scenario file not found: {path}')
    return path


class RecoveryCheck(Node):
    def __init__(self):
        super().__init__('s3_recovery_check')
        # s3, s3_60, s3_300 or any other scenario with a trolley_clear_after_s value.
        scenario = self.declare_parameter('scenario', 's3').value
        scenario_file = self.declare_parameter('scenario_file', '').value
        self.blocked_room = self.declare_parameter('blocked_room', 'room_2').value
        self.timeout_s = float(self.declare_parameter('timeout_s', 3600.0).value)

        self.scenario = load_scenario(scenario_path(scenario, scenario_file))
        self.clear_after = self.scenario.metadata.get('trolley_clear_after_s')
        if self.clear_after is None:
            raise ValueError(f'scenario {self.scenario.name} has no trolley_clear_after_s')
        rooms = [r.destination_id for r in self.scenario.requests]
        if self.blocked_room not in rooms:
            raise ValueError(f'no request in {self.scenario.name} goes to {self.blocked_room}')
        self.our_ids = set(r.request_id for r in self.scenario.requests)

        self.request_timeout_s = self.scenario.metadata.get('request_timeout_s')
        self.progress_seen = None  # newest run-clock time seen so far
        self.progress_wall = time.monotonic()  # wall-clock time when it last moved forward

        self.run_id = None
        self.ownership_time = None
        self.grants = {}
        self.statuses = []
        self.create_subscription(NavigationOwnership, 'delivery/ownership',
                                self._on_ownership, durable_qos(1))
        self.create_subscription(DecisionEvent, 'delivery/events',
                                self._on_event, durable_qos(100))
        self.create_subscription(DeliveryStatus, 'delivery/status',
                                self._on_status, durable_qos(100))
        self.get_logger().info(
            f'checking {self.scenario.name}: {self.blocked_room} must be delivered after the trolley '
            f'removal ({self.clear_after:.0f} s after the grant); waiting for the run-time limit '
            f'(grant + {self.request_timeout_s} s + {RUN_LIMIT_MARGIN_S:.0f} s), with a '
            f'stall timer of {self.timeout_s:.0f} wall-clock s without new run-clock time')

    def _on_ownership(self, message):
        if self.run_id is not None and message.run_id != self.run_id:
            self.get_logger().warning(f'run changed to {message.run_id}; checking the new run')
            self.ownership_time = None
            self.progress_seen = None
            self.progress_wall = time.monotonic()
        self.run_id = message.run_id
        timestamp = getattr(message, 'timestamp', None)
        if timestamp is not None:
            self.ownership_time = max(timestamp, self.ownership_time or timestamp)

    def _on_event(self, message):
        if message.source != 'task_manager' or message.event_type != 'ownership_changed':
            return
        details = json.loads(message.details_json or '{}')
        if not details.get('ready') or not details.get('ownership_id'):
            return
        known = self.grants.get(message.run_id)
        if known is None or message.timestamp < known:
            self.grants[message.run_id] = message.timestamp

    def _on_status(self, message):
        if message.request_id in self.our_ids:
            self.statuses.append((message.run_id, message.request_id, message.state,
                                message.timestamp, message.reason))

    def run_statuses(self):
        result = []
        for run, rid, state, t, reason in self.statuses:
            if run == self.run_id:
                result.append((rid, state, t, reason))
        return result

    def finished(self):
        if self.run_id is None:
            return False
        return all_finished(self.run_statuses(), self.scenario.requests)

    def latest_run_time(self):
        """Newest run-clock time seen for the current run, or None."""
        times = [t for _, _, t, _ in self.run_statuses()]
        if self.ownership_time is not None:
            times.append(self.ownership_time)
        return max(times) if times else None

    def run_limit_passed(self):
        """True once the run-clock time limit (grant + request timeout + margin) is over."""
        return past_run_limit(self.grants.get(self.run_id), self.request_timeout_s,
                              self.latest_run_time())

    def stalled(self, now):
        """True when the run clock has not moved forward for timeout_s wall-clock seconds.

        now is time.monotonic(). Every time latest_run_time() grows, the timer
        starts again, so only a stopped simulation ends the check this way.
        """
        latest = self.latest_run_time()
        if latest is not None and (self.progress_seen is None or latest > self.progress_seen):
            self.progress_seen = latest
            self.progress_wall = now
        return now - self.progress_wall >= self.timeout_s

    def keep_waiting(self, now):
        """True while the check should go on waiting for the run to finish."""
        return not self.finished() and not self.run_limit_passed() and not self.stalled(now)

    def run_limit_text(self):
        limit = run_time_limit(self.grants.get(self.run_id), self.request_timeout_s)
        if limit is not None and self.run_limit_passed():
            return f'the run-time limit of {limit:.0f} s'
        return f'{self.timeout_s:.0f} wall-clock s without new run-clock time'

    def report(self, timed_out):
        report = evaluate(self.run_statuses(), self.scenario.requests, self.blocked_room,
                          self.grants.get(self.run_id), float(self.clear_after))
        report['scenario'] = self.scenario.name
        report['run_id'] = self.run_id
        if self.run_id is None:
            report['problems'].insert(0, 'never received delivery ownership from the task manager')
        if timed_out:
            report['problems'].append(f'not all requests finished within {self.run_limit_text()}')
        report['passed'] = not report['problems']
        return report


def main(args=None):
    rclpy.init(args=args)
    node = None
    code = 1
    try:
        node = RecoveryCheck()
        while rclpy.ok() and node.keep_waiting(time.monotonic()):
            rclpy.spin_once(node, timeout_sec=0.1)
        report = node.report(timed_out=not node.finished())
        print(json.dumps(report, sort_keys=True), flush=True)
        if report['passed']:
            node.get_logger().info('S3 recovery check PASSED')
            code = 0
        else:
            node.get_logger().error('S3 recovery check FAILED: ' + '; '.join(report['problems']))
            code = 1
    except (ValueError, OSError) as error:
        print(f's3_recovery_check: {error}', file=sys.stderr)
        code = 2
    except (KeyboardInterrupt, ExternalShutdownException):
        code = 1
    except Exception as error:  # a crash must never look like a recovery FAIL (exit 1)
        print(f's3_recovery_check stopped with an error: {error!r}', file=sys.stderr)
        code = 2
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    sys.exit(code)


if __name__ == '__main__':
    main()