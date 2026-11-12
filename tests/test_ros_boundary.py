"""Test adapter logic with standard-library futures, without claiming ROS runtime coverage."""

from concurrent.futures import Future
import json
from pathlib import Path
from types import SimpleNamespace
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "ros2_ws/src/carehome_task_manager"))

from carehome_task_manager.integration import DestinationRegistry, DeliverySession
from carehome_task_manager.nav2_bridge import Nav2Bridge
from task_manager import DeliveryRequest, RequestState
from task_manager.mocks import ManualClock


def registry():
    return DestinationRegistry.from_dict({
        "test_fixture": True, "provenance": "unit-test coordinates only",
        "map_session_id": "test-map", "frame_id": "map",
        "destinations": {"room_2": {"x": 1, "y": 2, "yaw": 0, "path_cost": 5}},
    }, allow_test_fixtures=True)


class RegistryTests(unittest.TestCase):
    def test_fixture_coordinates_require_explicit_opt_in(self):
        with self.assertRaises(ValueError):
            DestinationRegistry.from_dict({
                "test_fixture": True, "provenance": "test", "frame_id": "map",
                "map_session_id": "test-map", "destinations": {},
            })

    def test_unknown_destination_is_unavailable_and_pose_is_not_invented(self):
        self.assertEqual(registry().get_cost("missing").status.value, "UNAVAILABLE")
        with self.assertRaises(KeyError):
            registry().poses["missing"]

    def test_invalid_coordinates_are_rejected(self):
        for value in (float("nan"), float("inf"), True, "1"):
            data = {"test_fixture": False, "provenance": "labelled SLAM map",
                    "map_session_id": "map", "frame_id": "map",
                    "destinations": {"room": {"x": value, "y": 0, "yaw": 0}}}
            with self.subTest(value=value), self.assertRaises(ValueError):
                DestinationRegistry.from_dict(data)


class FakeClient:
    def __init__(self):
        self.sent = []
        self.ready = True

    def server_is_ready(self):
        return self.ready

    def send_goal_async(self, goal, feedback_callback):
        future = Future()
        self.sent.append((goal, future, feedback_callback))
        return future


class FakeHandle:
    def __init__(self, accepted=True):
        self.accepted = accepted
        self.goal_id = SimpleNamespace(uuid=list(range(16)))
        self.result = Future()
        self.cancel = Future()
        self.cancel_calls = 0

    def get_result_async(self):
        return self.result

    def cancel_goal_async(self):
        self.cancel_calls += 1
        return self.cancel


class BoundaryTests(unittest.TestCase):
    def setUp(self):
        self.clock = ManualClock(10)
        self.client = FakeClient()
        self.audit = []
        self.bridge = Nav2Bridge(self.client, lambda attempt: attempt.destination_id,
                                 audit=lambda *args: self.audit.append(args),
                                 steady_clock=self.clock)
        self.session = DeliverySession(self.bridge, registry(), self.clock, "run")
        self.manager = self.session.manager
        self.bridge.manager = self.manager
        self.grant()

    def grant(self, **changes):
        fields = dict(run_id="run", timestamp=10, phase="DELIVERING", ready=True,
                      owner="DELIVERY", ownership_id="grant-1", map_session_id="test-map")
        fields.update(changes)
        self.session.apply_readiness(**fields)

    def submit(self, request_id="r"):
        self.manager.add(DeliveryRequest(request_id, "room_2", 3, 0))
        return self.session.dispatch()

    def accept(self):
        handle = FakeHandle()
        self.client.sent[-1][1].set_result(handle)
        return handle

    def result(self, handle, status=4, error_code=0):
        handle.result.set_result(SimpleNamespace(status=status, result=SimpleNamespace(
            error_code=error_code, error_msg="mock result")))

    def test_grant_requires_matching_run_map_and_delivery_owner(self):
        for changes in ({"run_id": "old"}, {"map_session_id": "old-map"},
                        {"owner": "EXPLORATION"}, {"phase": "EXPLORING"},
                        {"timestamp": 11}, {"timestamp": 9}):
            with self.subTest(changes=changes), self.assertRaises(ValueError):
                self.grant(**changes)

    def test_server_absence_keeps_request_pending_without_consuming_attempt(self):
        self.client.ready = False
        self.assertIsNone(self.submit())
        self.assertEqual(self.manager.state_of("r"), RequestState.PENDING)
        self.assertEqual(self.client.sent, [])

    def test_action_success_and_error_code_must_agree(self):
        self.submit()
        self.result(self.accept(), status=4, error_code=1)
        self.assertEqual(self.manager.state_of("r"), RequestState.FAILED)
        self.assertEqual(self.audit[-1][0], "nav2_result")

    def test_matching_success_completes_and_preserves_raw_result(self):
        attempt = self.submit()
        self.result(self.accept())
        self.assertEqual(self.manager.state_of("r"), RequestState.DELIVERED)
        self.assertEqual(self.audit[-1][1], attempt)
        self.assertEqual(self.audit[-1][2]["status"], 4)

    def test_native_uuid_bytes_are_normalized_before_json_publication(self):
        class NativeByte:
            # Like generated ROS NumPy uint8 fields: int-convertible, not JSON-native.
            def __init__(self, value):
                self.value = value

            def __int__(self):
                return self.value

        published = []

        def publish(event_type, attempt, details):
            published.append(json.loads(json.dumps(details, allow_nan=False)))

        self.bridge.audit = publish
        self.submit()
        handle = FakeHandle()
        handle.goal_id.uuid = [NativeByte(value) for value in range(16)]
        self.client.sent[-1][1].set_result(handle)
        self.assertEqual(self.manager.state_of("r"), RequestState.ACTIVE)
        self.assertEqual(published[0]["goal_uuid"], list(range(16)))
        self.result(handle)
        self.assertEqual(self.manager.state_of("r"), RequestState.DELIVERED)

    def test_rejected_action_does_not_deliver(self):
        self.submit()
        self.client.sent[-1][1].set_result(FakeHandle(accepted=False))
        self.assertEqual(self.manager.state_of("r"), RequestState.REJECTED)

    def test_revoke_waits_for_terminal_cancellation_before_quiescence(self):
        self.submit()
        handle = self.accept()
        self.grant(ready=False, owner="NONE", phase="EXPLORING")
        self.assertFalse(self.session.quiescent)
        handle.cancel.set_result(SimpleNamespace(return_code=0, goals_canceling=[
            SimpleNamespace(goal_id=handle.goal_id)]))
        self.assertFalse(self.session.quiescent)
        with self.assertRaises(ValueError):
            self.grant(ownership_id="grant-2")
        self.result(handle, status=5)
        self.assertTrue(self.session.quiescent)
        self.assertEqual(self.manager.state_of("r"), RequestState.CANCELLED)
        with self.assertRaises(ValueError):
            self.grant()  # retired grants cannot be replayed
        self.grant(ownership_id="grant-2")

    def test_old_grant_cannot_cancel_current_delivery(self):
        self.submit()
        self.accept()
        with self.assertRaises(ValueError):
            self.grant(ready=False, owner="NONE", ownership_id="old")
        self.assertEqual(self.manager.state_of("r"), RequestState.ACTIVE)

    def test_replaced_quiescent_grant_cannot_be_replayed(self):
        self.grant(ownership_id="grant-2")
        with self.assertRaises(ValueError):
            self.grant(ownership_id="grant-1")
        self.assertEqual(self.session.ownership_id, "grant-2")

    def test_revocation_must_match_map_session(self):
        self.submit()
        self.accept()
        with self.assertRaises(ValueError):
            self.grant(ready=False, owner="NONE", map_session_id="old-map")
        self.assertEqual(self.manager.state_of("r"), RequestState.ACTIVE)

    def test_revocation_before_acceptance_cancels_late_accepted_goal(self):
        self.submit()
        self.grant(ready=False, owner="NONE")
        handle = self.accept()
        self.assertEqual(handle.cancel_calls, 1)
        self.assertFalse(self.session.quiescent)
        self.result(handle, status=5)
        self.assertTrue(self.session.quiescent)

    def test_cancel_response_for_another_goal_does_not_confirm_our_cancel(self):
        self.submit()
        handle = self.accept()
        self.grant(ready=False, owner="NONE")
        handle.cancel.set_result(SimpleNamespace(return_code=0, goals_canceling=[
            SimpleNamespace(goal_id=SimpleNamespace(uuid=[99] * 16))]))
        self.assertEqual(self.manager.events[-1]["details"]["reason"], "cancellation_rejected")
        self.assertFalse(self.session.quiescent)

    def test_result_exception_retains_reservation(self):
        attempt = self.submit()
        handle = self.accept()
        handle.result.set_exception(RuntimeError("lost result"))
        self.assertEqual(self.manager.active, attempt)
        self.assertEqual(self.manager.events[-1]["event_type"], "staff_alert")

    def test_response_timeout_alerts_and_late_acceptance_is_still_tracked(self):
        self.submit()
        self.clock.advance(31)
        self.bridge.check_timeouts()
        self.assertEqual(self.manager.events[-1]["event_type"], "staff_alert")
        self.assertIsNone(self.session.dispatch())
        self.result(self.accept())
        self.assertEqual(self.manager.state_of("r"), RequestState.DELIVERED)

    def test_stale_feedback_cannot_affect_replacement(self):
        self.submit()
        old_feedback = self.client.sent[-1][2]
        self.result(self.accept())
        current = self.submit("next")
        self.accept()
        old_feedback(SimpleNamespace(feedback=SimpleNamespace(distance_remaining=0)))
        self.assertEqual(self.manager.active, current)
        self.assertEqual(self.manager.state_of("next"), RequestState.ACTIVE)

    def test_late_acceptance_after_stop_is_cancelled_with_slot_retained(self):
        attempt = self.submit()
        self.bridge.cancel_for_shutdown()
        handle = self.accept()
        self.assertEqual(handle.cancel_calls, 1)
        self.assertEqual(self.manager.active, attempt)
        self.assertEqual(self.manager.state_of("r"), RequestState.DISPATCHING)
        self.assertIsNone(self.session.dispatch())

    def test_stopped_bridge_does_not_send_new_goals(self):
        self.bridge.cancel_for_shutdown()
        self.assertIsNone(self.submit())
        self.assertEqual(self.client.sent, [])
        self.assertEqual(self.manager.state_of("r"), RequestState.PENDING)


if __name__ == "__main__":
    unittest.main()
