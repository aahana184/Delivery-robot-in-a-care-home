"""ROS-only smoke client: grant delivery ownership and verify one mock arrival."""

import json
import time
import uuid

import rclpy
from rclpy.node import Node

from carehome_interfaces.msg import DecisionEvent, DeliveryRequest, DeliveryStatus, NavigationOwnership
from carehome_interfaces.srv import SetDeliveryReadiness

from .node import durable_qos


class SmokeClient(Node):
    def __init__(self):
        super().__init__("delivery_mock_smoke_test")
        self.ownership = None
        self.status = None
        self.nav_result = False
        self.request_id = "smoke-" + uuid.uuid4().hex
        self.create_subscription(NavigationOwnership, "delivery/ownership",
                                 self._ownership, durable_qos())
        self.create_subscription(DeliveryStatus, "delivery/status", self._status, durable_qos(100))
        self.create_subscription(DecisionEvent, "delivery/events", self._event, durable_qos(100))
        self.publisher = self.create_publisher(DeliveryRequest, "delivery/requests", 100)
        self.client = self.create_client(SetDeliveryReadiness, "delivery/set_readiness")

    def _ownership(self, message):
        self.ownership = message

    def _status(self, message):
        if message.request_id == self.request_id:
            self.status = message

    def _event(self, message):
        if message.request_id == self.request_id and message.event_type == "nav2_result":
            details = json.loads(message.details_json)
            self.nav_result = details["status"] == 4 and details["error_code"] == 0


def main(args=None):
    rclpy.init(args=args)
    node = SmokeClient()
    deadline = time.monotonic() + 20

    def until(condition):
        # This loop is the executable's main thread, never a ROS callback.
        while rclpy.ok() and not condition():
            if time.monotonic() >= deadline:
                raise RuntimeError("mock smoke test timed out")
            rclpy.spin_once(node, timeout_sec=0.1)

    try:
        until(lambda: node.ownership is not None and node.client.service_is_ready()
              and node.publisher.get_subscription_count() > 0)
        ownership = node.ownership
        if not ownership.quiescent:
            raise RuntimeError("delivery client is not quiescent; use an isolated mock launch")
        request = SetDeliveryReadiness.Request()
        grant = request.readiness
        grant.run_id = ownership.run_id
        grant.timestamp = ownership.timestamp
        grant.phase = "DELIVERING"
        grant.ready = True
        grant.owner = "DELIVERY"
        grant.ownership_id = "mock-grant-" + uuid.uuid4().hex
        grant.map_session_id = "mock-map"
        grant.reason = "mock smoke test only; exploration is outside this test"
        future = node.client.call_async(request)
        until(future.done)
        response = future.result()
        if not response.accepted:
            raise RuntimeError(response.reason)
        delivery = DeliveryRequest()
        delivery.run_id = ownership.run_id
        delivery.request_id = node.request_id
        delivery.destination_id = "room_2"
        delivery.priority = 3
        delivery.created_at = response.timestamp
        node.publisher.publish(delivery)
        until(lambda: node.status is not None and (
            node.status.state in ("FAILED", "REJECTED", "CANCELLED", "ADMISSION_REJECTED")
            or (node.status.state == "DELIVERED" and node.nav_result)))
        if node.status.state != "DELIVERED":
            raise RuntimeError("unexpected final status: " + node.status.state)
        print(json.dumps({"mode": "ROS mock action smoke test", "state": node.status.state,
                          "request_id": node.request_id, "attempt_id": node.status.attempt_id,
                          "nav2_result_verified": node.nav_result}, sort_keys=True))
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
