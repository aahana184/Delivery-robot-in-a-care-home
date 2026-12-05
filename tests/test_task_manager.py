import json
import unittest

from task_manager import (
    CostStatus, DeliveryRequest, NavigationOutcome, PathCost, RequestState,
    TaskManager,
)
from task_manager.mocks import ManualClock, MockNavigation, MockPathCosts


class ModelTests(unittest.TestCase):
    def test_invalid_request_fields_are_rejected(self):
        invalid = {
            "request_id": ("", "  ", None, 1),
            "destination_id": ("", "  ", None, 2),
            "priority": (0, 4, True, 2.0, "3"),
            "created_at": (-1, float("nan"), float("inf"), True, "0"),
        }
        for field, values in invalid.items():
            for value in values:
                data = dict(request_id="r", destination_id="room_2",
                            priority=3, created_at=0)
                data[field] = value
                with self.subTest(field=field, value=value):
                    with self.assertRaises(ValueError):
                        DeliveryRequest(**data)

    def test_zero_creation_time_and_independent_room_priority_are_valid(self):
        request = DeliveryRequest("r", "room_2", 3, 0)
        self.assertEqual((request.destination_id, request.priority, request.created_at),
                         ("room_2", 3, 0))

    def test_invalid_or_ambiguous_path_costs_are_rejected(self):
        for value in (-1, float("nan"), float("inf"), True, "1", None):
            with self.subTest(value=value), self.assertRaises(ValueError):
                PathCost(CostStatus.KNOWN, value)
        for status in (CostStatus.UNKNOWN, CostStatus.UNAVAILABLE):
            with self.subTest(status=status), self.assertRaises(ValueError):
                PathCost(status, 0)
        with self.assertRaises(ValueError):
            PathCost("unknown")


class SchedulerTests(unittest.TestCase):
    def setUp(self):
        self.clock = ManualClock(100)
        self.navigation = MockNavigation()
        self.costs = MockPathCosts()
        self.manager = TaskManager(self.navigation, self.costs,
                                   clock=self.clock, run_id="test-run")
        self.manager.set_readiness(True, "delivery-1")

    def add(self, request_id, priority=2, cost=None, created_at=10):
        request = DeliveryRequest(request_id, "room_" + request_id,
                                  priority, created_at)
        if cost is not None:
            self.costs.costs[request.destination_id] = PathCost(CostStatus.KNOWN, cost)
        self.manager.add(request)
        return request

    def finish(self, attempt, outcome=NavigationOutcome.SUCCEEDED):
        self.manager.on_goal_response(attempt.attempt_id, True)
        self.manager.on_result(attempt.attempt_id, outcome)

    def drain(self):
        order = []
        while True:
            attempt = self.manager.dispatch()
            if attempt is None:
                return order
            order.append(attempt.request_id)
            self.finish(attempt)

    def test_empty_queue_sends_no_goal(self):
        self.assertIsNone(self.manager.dispatch())
        self.assertIsNone(self.manager.active)
        self.assertEqual(self.navigation.submitted, [])

    def test_highest_priority_wins_over_path_cost_and_age(self):
        self.add("low", priority=1, cost=0, created_at=0)
        self.add("urgent", priority=3, cost=100, created_at=90)
        self.add("normal", priority=2, cost=1)
        self.assertEqual(self.drain(), ["urgent", "normal", "low"])

    def test_cheapest_path_wins_within_equal_priority(self):
        self.add("far", cost=20, created_at=0)
        self.add("near", cost=2, created_at=50)
        self.assertEqual(self.drain(), ["near", "far"])

    def test_equal_costs_use_age_then_lexicographic_request_id(self):
        self.add("b", cost=5, created_at=10)
        self.add("a", cost=5, created_at=10)
        self.add("old", cost=5, created_at=0)
        self.assertEqual(self.drain(), ["old", "a", "b"])

    def test_unknown_cost_is_after_known_cost_including_zero(self):
        self.add("unknown", created_at=0)
        self.add("known", cost=100, created_at=90)
        self.add("zero", cost=0, created_at=90)
        self.assertEqual(self.drain(), ["zero", "known", "unknown"])

    def test_unknown_urgent_request_still_precedes_known_lower_priority(self):
        self.add("normal", cost=0)
        self.add("urgent", priority=3)
        self.assertEqual(self.drain(), ["urgent", "normal"])

    def test_unavailable_request_waits_and_can_be_reassessed(self):
        self.add("blocked", priority=3)
        self.costs.costs["room_blocked"] = PathCost(CostStatus.UNAVAILABLE)
        self.add("reachable", priority=1, cost=5)
        self.assertEqual(self.drain(), ["reachable"])
        self.assertEqual(self.manager.state_of("blocked"), RequestState.PENDING)
        self.costs.costs["room_blocked"] = PathCost(CostStatus.KNOWN, 4)
        self.assertEqual(self.drain(), ["blocked"])

    def test_all_unavailable_returns_without_submitting_or_retrying(self):
        self.add("blocked")
        self.costs.costs["room_blocked"] = PathCost(CostStatus.UNAVAILABLE)
        self.assertIsNone(self.manager.dispatch())
        self.assertEqual(self.manager.state_of("blocked"), RequestState.PENDING)
        self.assertEqual(self.navigation.submitted, [])

    def test_duplicate_is_idempotent_even_after_completion(self):
        request = self.add("one")
        self.assertFalse(self.manager.add(request))
        self.assertEqual(self.drain(), ["one"])
        self.assertFalse(self.manager.add(request))
        self.assertIsNone(self.manager.dispatch())
        self.assertEqual(self.manager.state_of("one"), RequestState.DELIVERED)

    def test_conflicting_id_does_not_replace_original(self):
        self.add("one", priority=1)
        with self.assertRaises(ValueError):
            self.manager.add(DeliveryRequest("one", "other_room", 3, 10))
        attempt = self.manager.dispatch()
        self.assertEqual(attempt.destination_id, "room_one")
        self.assertTrue(any(e["event_type"] == "request_rejected"
                            for e in self.manager.events))

    def test_future_request_is_not_admitted(self):
        with self.assertRaises(ValueError):
            self.manager.add(DeliveryRequest("future", "room_2", 3, 101))
        self.assertEqual(self.manager.pending, ())

    def test_arbitrary_objects_are_not_admitted(self):
        with self.assertRaises(TypeError):
            self.manager.add({"request_id": "one"})
        self.assertEqual(self.manager.pending, ())

    def test_readiness_and_owner_are_required(self):
        self.manager.set_readiness(False)
        self.add("one")
        self.assertIsNone(self.manager.dispatch())
        with self.assertRaises(ValueError):
            self.manager.set_readiness(True)
        self.manager.set_readiness(True, "delivery-2")
        self.assertEqual(self.manager.dispatch().ownership_id, "delivery-2")

    def test_submission_reserves_the_only_slot_before_acceptance(self):
        self.add("one", priority=3)
        self.add("two")
        attempt = self.manager.dispatch()
        self.assertNotEqual(attempt.attempt_id, attempt.request_id)
        self.assertEqual(self.manager.state_of("one"), RequestState.DISPATCHING)
        self.assertIsNone(self.manager.dispatch())
        self.assertEqual(len(self.navigation.submitted), 1)
        self.finish(attempt)
        self.assertEqual(self.manager.dispatch().request_id, "two")

    def test_only_matching_accepted_success_marks_delivery(self):
        self.add("one")
        attempt = self.manager.dispatch()
        self.manager.on_result("stale", NavigationOutcome.SUCCEEDED)
        self.manager.on_result(attempt.attempt_id, NavigationOutcome.SUCCEEDED)
        self.assertEqual(self.manager.state_of("one"), RequestState.DISPATCHING)
        self.manager.on_goal_response(attempt.attempt_id, True)
        self.assertEqual(self.manager.state_of("one"), RequestState.ACTIVE)
        self.manager.on_result(attempt.attempt_id, NavigationOutcome.SUCCEEDED)
        self.assertEqual(self.manager.state_of("one"), RequestState.DELIVERED)
        self.assertIsNone(self.manager.active)

    def test_failed_goal_is_terminal_without_automatic_retry(self):
        self.add("one")
        self.finish(self.manager.dispatch(), NavigationOutcome.FAILED)
        self.assertEqual(self.manager.state_of("one"), RequestState.FAILED)
        self.assertIsNone(self.manager.dispatch())

    def test_rejected_submission_releases_slot_without_delivery(self):
        self.add("one")
        attempt = self.manager.dispatch()
        self.manager.on_goal_response(attempt.attempt_id, False)
        self.assertEqual(self.manager.state_of("one"), RequestState.REJECTED)
        self.assertIsNone(self.manager.active)

    def test_terminal_navigation_cancellation_is_not_delivery(self):
        self.add("one")
        self.finish(self.manager.dispatch(), NavigationOutcome.CANCELLED)
        self.assertEqual(self.manager.state_of("one"), RequestState.CANCELLED)

    def test_cancel_pending_never_submits(self):
        self.add("one")
        self.assertTrue(self.manager.cancel("one"))
        self.assertEqual(self.manager.state_of("one"), RequestState.CANCELLED)
        self.assertIsNone(self.manager.dispatch())
        self.assertFalse(self.manager.cancel("one"))

    def test_urgent_arrival_waits_for_active_delivery_then_goes_first(self):
        self.add("current", priority=2)
        current = self.manager.dispatch()
        self.manager.on_goal_response(current.attempt_id, True)
        self.add("waiting", priority=1)
        self.add("urgent", priority=3)
        self.assertIsNone(self.manager.dispatch())
        self.assertEqual(self.navigation.cancel_requested, [])
        self.manager.on_result(current.attempt_id, NavigationOutcome.SUCCEEDED)
        self.assertEqual(self.drain(), ["urgent", "waiting"])

    def test_feedback_is_logged_without_completing_delivery(self):
        self.add("one")
        attempt = self.manager.dispatch()
        self.manager.on_goal_response(attempt.attempt_id, True)
        self.clock.advance(2)
        self.manager.on_feedback(attempt.attempt_id, {"distance_remaining": 0})
        self.assertEqual(self.manager.state_of("one"), RequestState.ACTIVE)
        event = self.manager.events[-1]
        self.assertEqual(event["event_type"], "navigation_feedback")
        self.assertEqual(event["timestamp"], 102)
        self.assertEqual(event["request_id"], "one")
        self.assertEqual(event["attempt_id"], attempt.attempt_id)

    def test_events_are_json_serializable_and_describe_outcomes(self):
        self.add("one")
        self.finish(self.manager.dispatch())
        events = json.loads(json.dumps(self.manager.events, allow_nan=False))
        states = [e["details"]["new_state"] for e in events
                  if e["event_type"] == "state_changed"]
        self.assertEqual(states, ["PENDING", "DISPATCHING", "ACTIVE", "DELIVERED"])
        self.assertEqual([e["sequence"] for e in events], list(range(1, len(events) + 1)))
        self.assertTrue(all(e["run_id"] == "test-run" for e in events))

    def test_cancel_acknowledgement_does_not_release_goal(self):
        self.add("one", priority=3)
        self.add("two")
        attempt = self.manager.dispatch()
        self.manager.on_goal_response(attempt.attempt_id, True)
        self.manager.cancel("one")
        self.manager.on_cancel_response(attempt.attempt_id, True)
        self.assertEqual(self.manager.state_of("one"), RequestState.CANCELLING)
        self.assertIsNone(self.manager.dispatch())
        self.assertEqual(len(self.navigation.submitted), 1)
        self.manager.on_result(attempt.attempt_id, NavigationOutcome.CANCELLED)
        self.assertEqual(self.manager.dispatch().request_id, "two")

    def test_rejected_cancellation_retains_slot_and_alerts_once(self):
        self.add("one")
        attempt = self.manager.dispatch()
        self.manager.on_goal_response(attempt.attempt_id, True)
        self.manager.cancel("one")
        self.manager.on_cancel_response(attempt.attempt_id, False)
        self.manager.on_cancel_response(attempt.attempt_id, False)
        alerts = [e for e in self.manager.events if e["event_type"] == "staff_alert"]
        self.assertEqual(len(alerts), 1)
        self.assertEqual(alerts[0]["details"]["reason"], "cancellation_rejected")
        self.assertEqual(self.manager.active, attempt)
        self.assertIsNone(self.manager.dispatch())

    def test_cancel_before_acceptance_waits_then_cancels_matching_goal(self):
        self.add("one")
        attempt = self.manager.dispatch()
        self.manager.cancel("one")
        self.assertEqual(self.navigation.cancel_requested, [])
        self.assertIsNone(self.manager.dispatch())
        self.manager.on_goal_response(attempt.attempt_id, True)
        self.assertEqual(self.navigation.cancel_requested, [attempt.attempt_id])
        self.assertEqual(self.manager.state_of("one"), RequestState.CANCELLING)
        self.manager.on_result(attempt.attempt_id, NavigationOutcome.CANCELLED)
        self.assertEqual(self.manager.state_of("one"), RequestState.CANCELLED)

    def test_rejection_while_cancelling_releases_slot(self):
        self.add("one")
        attempt = self.manager.dispatch()
        self.manager.cancel("one")
        self.manager.on_goal_response(attempt.attempt_id, False)
        self.assertEqual(self.manager.state_of("one"), RequestState.REJECTED)
        self.assertIsNone(self.manager.active)

    def test_success_during_cancellation_uses_actual_terminal_result(self):
        self.add("one")
        attempt = self.manager.dispatch()
        self.manager.on_goal_response(attempt.attempt_id, True)
        self.manager.cancel("one")
        self.manager.on_result(attempt.attempt_id, NavigationOutcome.SUCCEEDED)
        self.assertEqual(self.manager.state_of("one"), RequestState.DELIVERED)
        self.assertIsNone(self.manager.active)

    def test_duplicate_goal_responses_cannot_cancel_or_reject_accepted_goal(self):
        self.add("one")
        attempt = self.manager.dispatch()
        self.manager.on_goal_response(attempt.attempt_id, True)
        self.manager.on_goal_response(attempt.attempt_id, False)
        self.assertEqual(self.manager.state_of("one"), RequestState.ACTIVE)
        self.manager.cancel("one")
        self.manager.on_goal_response(attempt.attempt_id, True)
        self.manager.cancel("one")
        self.assertEqual(self.navigation.cancel_requested, [attempt.attempt_id])
        self.assertEqual(self.manager.state_of("one"), RequestState.CANCELLING)

    def test_stale_callbacks_cannot_change_replacement_goal(self):
        self.add("one", priority=3)
        self.add("two")
        old = self.manager.dispatch()
        self.finish(old)
        current = self.manager.dispatch()
        self.manager.on_goal_response(current.attempt_id, True)
        self.manager.on_goal_response(old.attempt_id, False)
        self.manager.on_feedback(old.attempt_id, {"distance_remaining": 0})
        self.manager.on_cancel_response(old.attempt_id, True)
        self.manager.on_result(old.attempt_id, NavigationOutcome.SUCCEEDED)
        self.manager.on_transport_error(old.attempt_id, "result", "old timeout")
        self.assertEqual(self.manager.active, current)
        self.assertEqual(self.manager.state_of("two"), RequestState.ACTIVE)
        self.assertNotEqual(old.attempt_id, current.attempt_id)

    def test_readiness_loss_cancels_and_prevents_early_ownership_transfer(self):
        self.add("one")
        attempt = self.manager.dispatch()
        self.manager.on_goal_response(attempt.attempt_id, True)
        self.manager.set_readiness(False)
        self.assertEqual(self.navigation.cancel_requested, [attempt.attempt_id])
        with self.assertRaises(ValueError):
            self.manager.set_readiness(True, "delivery-2")
        self.assertEqual(self.manager.active.ownership_id, "delivery-1")
        self.manager.on_result(attempt.attempt_id, NavigationOutcome.CANCELLED)
        self.add("two")
        self.assertIsNone(self.manager.dispatch())
        self.manager.set_readiness(True, "delivery-2")
        self.assertEqual(self.manager.dispatch().ownership_id, "delivery-2")

    def test_uncertain_submission_retains_slot_and_accepts_late_response(self):
        def uncertain_submit(attempt):
            raise RuntimeError("connection lost after send")
        self.navigation.submit = uncertain_submit
        self.add("one")
        attempt = self.manager.dispatch()
        self.assertEqual(self.manager.state_of("one"), RequestState.DISPATCHING)
        self.assertIsNone(self.manager.dispatch())
        self.assertEqual(self.manager.events[-1]["event_type"], "staff_alert")
        self.finish(attempt)
        self.assertEqual(self.manager.state_of("one"), RequestState.DELIVERED)

    def test_cancel_transport_error_cannot_release_active_goal(self):
        def uncertain_cancel(attempt_id):
            raise RuntimeError("cancel service unavailable")
        self.navigation.cancel = uncertain_cancel
        self.add("one")
        attempt = self.manager.dispatch()
        self.manager.on_goal_response(attempt.attempt_id, True)
        self.manager.cancel("one")
        self.assertEqual(self.manager.state_of("one"), RequestState.CANCELLING)
        self.assertEqual(self.manager.active, attempt)
        self.assertIsNone(self.manager.dispatch())
        self.assertEqual(self.manager.events[-1]["details"]["operation"], "cancel")

    def test_lost_result_alerts_once_without_allowing_replacement(self):
        self.add("one")
        attempt = self.manager.dispatch()
        self.manager.on_goal_response(attempt.attempt_id, True)
        for _ in range(3):
            self.manager.on_transport_error(attempt.attempt_id, "result", "timeout")
        alerts = [e for e in self.manager.events if e["event_type"] == "staff_alert"]
        self.assertEqual(len(alerts), 1)
        self.assertEqual(self.manager.active, attempt)
        self.assertIsNone(self.manager.dispatch())
        self.manager.on_result(attempt.attempt_id, NavigationOutcome.FAILED)
        self.assertEqual(self.manager.state_of("one"), RequestState.FAILED)

    def test_inline_callbacks_cannot_overwrite_reservation(self):
        def submit_inline(attempt):
            self.assertIsNone(self.manager.dispatch())
            self.manager.on_goal_response(attempt.attempt_id, True)
            self.manager.on_result(attempt.attempt_id, NavigationOutcome.SUCCEEDED)
        self.navigation.submit = submit_inline
        self.add("one")
        self.manager.dispatch()
        self.assertEqual(self.manager.state_of("one"), RequestState.DELIVERED)
        self.assertIsNone(self.manager.active)

    def test_path_provider_error_does_not_lose_pending_requests(self):
        def failing_cost(destination):
            raise RuntimeError("no cached estimate")
        self.costs.get_cost = failing_cost
        self.add("one")
        with self.assertRaises(RuntimeError):
            self.manager.dispatch()
        self.assertEqual(self.manager.state_of("one"), RequestState.PENDING)
        self.assertIsNone(self.manager.active)

    def test_clock_reset_or_invalid_clock_does_not_mutate_request(self):
        # A fresh manager for each value: a backwards step (99) invalidates the clock
        # for good, which would otherwise hide whether NaN, inf and bool are rejected.
        for value in (99, -1, float("nan"), float("inf"), True):
            with self.subTest(clock=value):
                self.setUp()
                self.add("one")
                self.clock.value = value
                with self.assertRaises(ValueError):
                    self.manager.dispatch()
                self.assertEqual(self.manager.state_of("one"), RequestState.PENDING)
                self.assertIsNone(self.manager.active)

    def test_non_json_feedback_is_rejected_without_changing_state(self):
        self.add("one")
        attempt = self.manager.dispatch()
        self.manager.on_goal_response(attempt.attempt_id, True)
        with self.assertRaises(ValueError):
            self.manager.on_feedback(attempt.attempt_id, {"distance_remaining": float("nan")})
        self.assertEqual(self.manager.state_of("one"), RequestState.ACTIVE)

    def test_clock_reset_permanently_invalidates_run_after_catchup(self):
        self.add("one", priority=3)
        self.add("two")
        attempt = self.manager.dispatch()
        self.manager.on_goal_response(attempt.attempt_id, True)
        self.clock.value = 0
        with self.assertRaises(ValueError):
            self.manager.dispatch()
        self.clock.value = 101
        with self.assertRaises(ValueError):
            self.manager.on_result(attempt.attempt_id, NavigationOutcome.SUCCEEDED)
        with self.assertRaises(ValueError):
            self.manager.dispatch()
        with self.assertRaises(ValueError):
            self.manager.add(DeliveryRequest("late", "room_late", 3, 101))
        self.assertEqual(self.manager.state_of("one"), RequestState.ACTIVE)
        self.assertEqual(self.manager.active, attempt)
        self.assertEqual(len(self.navigation.submitted), 1)

    def test_request_id_cannot_equal_its_navigation_attempt_id(self):
        request_id = "test-run/navigation/1"
        self.add(request_id)
        attempt = self.manager.dispatch()
        self.assertNotEqual(attempt.attempt_id, request_id)
        self.finish(attempt)
        self.assertEqual(self.manager.state_of(request_id), RequestState.DELIVERED)


if __name__ == "__main__":
    unittest.main()
