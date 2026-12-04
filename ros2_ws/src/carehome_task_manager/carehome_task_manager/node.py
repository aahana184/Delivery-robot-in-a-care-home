"""ROS delivery node. The single-threaded executor serializes every core call."""

import json
import math
import os
import uuid
from pathlib import Path

from nav2_msgs.action import NavigateToPose
import rclpy
from rclpy.action import ActionClient
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_srvs.srv import Trigger

from carehome_interfaces.msg import (
    BlockageObservation, DecisionEvent, DeliveryRequest, DeliveryStatus, NavigationOwnership,
)
from carehome_interfaces.srv import SetDeliveryReadiness
from task_manager import DeliveryRequest as CoreRequest
from task_manager.experiment_logger import ExperimentLogger
from task_manager.policy import (PolicyConfig, BlockageObservation as CoreObservation,
                                 BlockageStatus)

from .integration import DeliverySession, DestinationRegistry
from .nav2_bridge import Nav2Bridge


def durable_qos(depth=1):
    return QoSProfile(depth=depth, reliability=ReliabilityPolicy.RELIABLE,
                      durability=DurabilityPolicy.TRANSIENT_LOCAL)


class DeliveryTaskManagerNode(Node):
    def __init__(self):
        super().__init__("delivery_task_manager")
        run_id = self.declare_parameter("run_id", uuid.uuid4().hex).value
        filename = self.declare_parameter("destinations_file", "").value
        allow_fixture = self.declare_parameter("allow_test_fixtures", False).value
        defer_destinations = self.declare_parameter('defer_destinations', False).value
        lease_s = self.declare_parameter('readiness_lease_s', 0.0).value
        action_name = self.declare_parameter("navigation_action", "navigate_to_pose").value
        response_timeout = self.declare_parameter("response_timeout_s", 30.0).value
        result_timeout = self.declare_parameter("result_timeout_s", 120.0).value
        if any(isinstance(t, bool) or not math.isfinite(t) or t <= 0
               for t in (response_timeout, result_timeout)):
            raise ValueError("transport timeouts must be positive finite seconds")
        self.event_logger = ExperimentLogger.optional(
            os.environ.get("CAREHOME_LOG_DIR"), self.get_logger().warning)
        policy = PolicyConfig(
            enforce_adaptive_attempt_timeout=self.declare_parameter("enforce_adaptive_attempt_timeout", False).value,
            attempt_timeout_s=self.declare_parameter("attempt_timeout_s", 180.0).value,
            mode=self.declare_parameter("policy_mode", "baseline").value,
            blockage_threshold_s=self.declare_parameter("blockage_threshold_s", 20.0).value,
            retry_cooldown_s=self.declare_parameter("retry_cooldown_s", 20.0).value,
            max_attempts=self.declare_parameter("max_attempts", 3).value,
            request_timeout_s=self.declare_parameter("request_timeout_s", 300.0).value)
        self._destinations_file, self._allow_fixture = filename, allow_fixture
        self.destinations = (DestinationRegistry('', 'map', {})
                             if defer_destinations and not Path(filename).is_file()
                             else DestinationRegistry.from_file(filename, allow_test_fixtures=allow_fixture))
        self._origin = self.get_clock().now()
        self._last_elapsed = 0.0
        self._faulted = ""
        self._records = {}
        self._event_offset = 0
        self._adapter_sequence = 0
        self._ownership_key = None
        self._status_pub = self.create_publisher(DeliveryStatus, "delivery/status", durable_qos(100))
        self._event_pub = self.create_publisher(DecisionEvent, "delivery/events", durable_qos(100))
        self._ownership_pub = self.create_publisher(
            NavigationOwnership, "delivery/ownership", durable_qos())
        self._client = ActionClient(self, NavigateToPose, action_name)
        self.bridge = Nav2Bridge(
            self._client, self._make_goal, audit=self._audit, changed=self._flush,
            policy_mode=policy.mode,
            retry_patience_exceeded=policy.enforce_adaptive_attempt_timeout,
            fault=self._fault, response_timeout=response_timeout, result_timeout=result_timeout)
        self.session = DeliverySession(self.bridge, self.destinations, self._elapsed, run_id,
                                       policy=policy, lease_s=lease_s)
        self.manager = self.session.manager
        self.bridge.manager = self.manager
        self._request_sub = self.create_subscription(
            DeliveryRequest, "delivery/requests", self._on_request, 100)
        self._blockage_sub = self.create_subscription(
            BlockageObservation, "delivery/blockage", self._on_blockage, 100)
        self._readiness_service = self.create_service(
            SetDeliveryReadiness, "delivery/set_readiness", self._on_readiness)
        self.create_service(Trigger, 'delivery/experiment_log_status', self._experiment_log_status)
        self.create_service(Trigger, 'delivery/reload_destinations', self._reload_destinations)
        # Discovery/transport monitoring uses steady time even if simulation pauses.
        self._timer = self.create_timer(0.1, self._tick, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self._audit("adapter_configured", None, {
            "navigation_action": action_name, "destinations_file": filename,
            "test_fixture": self.destinations.test_fixture,
            "provenance": self.destinations.provenance,
            "response_timeout_s": response_timeout, "result_timeout_s": result_timeout,
        })
        self._flush()

    def _elapsed(self):
        return (self.get_clock().now().nanoseconds - self._origin.nanoseconds) / 1e9

    def _reload_destinations(self, request, response):
        try:
            if self._faulted:
                raise ValueError(self._faulted)
            replacement = DestinationRegistry.from_file(
                self._destinations_file, allow_test_fixtures=self._allow_fixture)
            self.session.replace_destinations(replacement)
            self.destinations = replacement
            response.success = True
            response.message = json.dumps({'sha256': replacement.fingerprint,
                                           'map_session_id': replacement.map_session_id})
            self._audit('destinations_reloaded', None, {
                'map_session_id': replacement.map_session_id,
                'provenance': replacement.provenance, 'destinations': sorted(replacement.poses)})
        except (OSError, ValueError, TypeError, KeyError) as exc:
            response.success, response.message = False, str(exc)
        self._flush()
        return response

    def _event_time(self):
        return self._last_elapsed if self._faulted else max(0.0, self._elapsed())

    def _make_goal(self, attempt):
        pose = self.destinations.poses[attempt.destination_id]
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = self.destinations.frame_id
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(pose.x)
        goal.pose.pose.position.y = float(pose.y)
        goal.pose.pose.orientation.z = math.sin(pose.yaw / 2)
        goal.pose.pose.orientation.w = math.cos(pose.yaw / 2)
        return goal

    def _on_request(self, message):
        try:
            if self._faulted:
                raise ValueError(self._faulted)
            if message.run_id != self.manager.run_id:
                raise ValueError("request run_id does not match this node")
            request = CoreRequest(message.request_id, message.destination_id,
                                  message.priority, message.created_at)
            self.manager.add(request)
            self._records.setdefault(request.request_id, request)
        except (ValueError, TypeError) as exc:
            self._audit("admission_rejected", None, {
                "request_id": message.request_id, "reason": str(exc),
            })
            self._publish_status(message, "ADMISSION_REJECTED", "", str(exc), self._event_time())
        self._flush()

    def _on_blockage(self, message):
        try:
            if self._faulted:
                raise ValueError(self._faulted)
            observation = CoreObservation(
                run_id=message.run_id, attempt_id=message.attempt_id,
                ownership_id=message.ownership_id, destination_id=message.destination_id,
                observation_id=message.observation_id, source=message.source,
                timestamp=message.timestamp, valid_until=message.valid_until,
                status=BlockageStatus(message.status))
            if not self.manager.on_blockage(observation):
                self._audit("blockage_ignored", None, {
                    "attempt_id": message.attempt_id, "reason": "stale_inapplicable_or_policy_disabled"})
        except (TypeError, ValueError) as exc:
            self._audit("blockage_ignored", None, {"attempt_id": message.attempt_id, "reason": str(exc)})
        self._flush()

    def _on_readiness(self, request, response):
        try:
            if self._faulted:
                raise ValueError(self._faulted)
            fields = ("run_id", "timestamp", "phase", "ready", "owner",
                      "ownership_id", "map_session_id", "reason")
            self.session.apply_readiness(**{
                key: getattr(request.readiness, key) for key in fields})
            response.accepted = True
            response.reason = "delivery grant applied" if self.session.ready else "revocation applied"
        except ValueError as exc:
            response.accepted = False
            response.reason = str(exc)
            self._audit("readiness_rejected", None, {"reason": str(exc)})
        response.quiescent = self.session.quiescent and not bool(self._faulted)
        response.run_id = self.manager.run_id
        response.ownership_id = self.session.ownership_id
        response.map_session_id = self.session.map_session_id
        response.timestamp = self._event_time()
        self._flush()
        return response

    def _tick(self):
        if self._faulted:
            return
        try:
            elapsed = self._elapsed()
            if elapsed < self._last_elapsed:
                raise ValueError("ROS clock reset: reconcile navigation and start a new run")
            self._last_elapsed = elapsed
            self.bridge.check_timeouts()
            self.session.dispatch()
            self._flush()
        except (ValueError, TypeError, RuntimeError) as exc:
            self._fault(str(exc))

    def _fault(self, reason):
        if self._faulted:
            return
        self._faulted = reason
        self.session.ready = False
        self.bridge.cancel_for_shutdown()
        self.get_logger().error(reason)
        self._audit("staff_alert", self.manager.active, {
            "reason": "adapter_fault", "message": reason,
            "severity": "error", "suggested_action": "Reconcile goals before transferring ownership",
        })
        self._flush()

    def _audit(self, event_type, attempt, details):
        self._adapter_sequence += 1
        self._publish_event({
            "schema_version": 1, "run_id": self.session.manager.run_id,
            "source": "task_manager_ros", "sequence": self._adapter_sequence,
            "timestamp": self._event_time(), "event_type": event_type,
            "request_id": attempt.request_id if attempt else details.get("request_id"),
            "attempt_id": attempt.attempt_id if attempt else None, "details": details,
        })

    def _experiment_log_status(self, request, response):
        response.success = self.event_logger is not None and self.event_logger.error is None
        response.message = (str(self.event_logger.error or "") if self.event_logger is not None
                            else "experiment logging is disabled")
        return response

    def _publish_event(self, event):
        message = DecisionEvent()
        for key in ("schema_version", "run_id", "source", "sequence", "event_type"):
            setattr(message, key, event[key])
        message.timestamp = float(event["timestamp"])
        message.request_id = event["request_id"] or ""
        message.attempt_id = event["attempt_id"] or ""
        message.details_json = json.dumps(event["details"], allow_nan=False, sort_keys=True)
        self._event_pub.publish(message)
        if self.event_logger is not None:
            self.event_logger.write_event(event)

    def _publish_status(self, request, state, attempt_id, reason, timestamp):
        message = DeliveryStatus()
        message.run_id = self.manager.run_id
        message.timestamp = float(timestamp)
        message.request_id = request.request_id
        message.destination_id = request.destination_id
        message.priority = request.priority
        message.state = state
        message.attempt_id = attempt_id
        message.reason = reason
        self._status_pub.publish(message)

    def _flush(self):
        while self._event_offset < len(self.manager.events):
            event = self.manager.events[self._event_offset]
            self._publish_event(event)
            if event["event_type"] == "state_changed":
                request = self._records.get(event["request_id"])
                if request is not None:
                    self._publish_status(request, event["details"]["new_state"],
                                         event["attempt_id"] or "", event["details"]["reason"],
                                         event["timestamp"])
            self._event_offset += 1
        key = (self.session.ready, self.session.quiescent, self.session.ownership_id,
               self.session.map_session_id, self._faulted, int(self._event_time()))
        if key != self._ownership_key:
            message = NavigationOwnership()
            message.run_id = self.manager.run_id
            message.timestamp = self._event_time()
            message.clock_origin = self._origin.to_msg()
            message.ownership_id = self.session.ownership_id
            message.map_session_id = self.session.map_session_id
            message.ready = self.session.ready and not bool(self._faulted)
            message.quiescent = self.session.quiescent and not bool(self._faulted)
            message.reason = self._faulted
            self._ownership_pub.publish(message)
            self._ownership_key = key


def main(args=None):
    rclpy.init(args=args)
    node = DeliveryTaskManagerNode()
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.bridge.cancel_for_shutdown()
        node.destroy_node()
        executor.shutdown()
        rclpy.try_shutdown()
