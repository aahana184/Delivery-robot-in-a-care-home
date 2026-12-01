import unittest

from task_manager.core import TaskManager
from task_manager.mocks import ManualClock, MockNavigation, MockPathCosts
from task_manager.models import CostStatus, DeliveryRequest, NavigationOutcome, PathCost
from task_manager.policy import FailureReason, PolicyConfig


class FixedOrderTests(unittest.TestCase):
    def test_cost_refresh_and_failed_attempt_do_not_reorder_batch(self):
        clock = ManualClock()
        costs = MockPathCosts()
        manager = TaskManager(MockNavigation(), costs, clock=clock, run_id="fixed-test",
                              policy=PolicyConfig(mode="fixed_order", max_attempts=2))
        manager.set_readiness(True, "owner")
        for room, distance in (("room_2", 1), ("room_1", 3)):
            costs.costs[room] = PathCost(CostStatus.KNOWN, distance)
            manager.add(DeliveryRequest(room, room, 2, clock()))
        costs.costs["room_1"] = PathCost(CostStatus.KNOWN, 0)
        for number in range(2):
            attempt = manager.dispatch()
            self.assertEqual(attempt.destination_id, "room_2")
            manager.on_goal_response(attempt.attempt_id, True)
            manager.on_result(attempt.attempt_id, NavigationOutcome.FAILED,
                              failure=FailureReason.BLOCKED)
            if number == 0:
                self.assertIsNone(manager.dispatch())
                clock.advance(manager.policy.retry_cooldown_s)
        self.assertEqual(manager.dispatch().destination_id, "room_1")

    def test_unavailable_head_waits_without_hiding_reachable_requests(self):
        clock = ManualClock()
        costs = MockPathCosts({"room_1": PathCost(CostStatus.UNAVAILABLE)})
        manager = TaskManager(MockNavigation(), costs, clock=clock, run_id="test",
                              policy=PolicyConfig(mode="fixed_order"))
        manager.set_readiness(True, "owner")
        for _ in range(3):
            self.assertIsNone(manager.dispatch())
        self.assertFalse(any(e["event_type"] == "decision" for e in manager.events))
        manager.add(DeliveryRequest("first", "room_1", 3, 0))
        for _ in range(3):
            self.assertIsNone(manager.dispatch())
        waits = [e for e in manager.events if e["details"].get("decision") == "WAIT"]
        self.assertEqual(len(waits), 1)
        manager.add(DeliveryRequest("next", "room_2", 2, 0))
        attempt = manager.dispatch()
        self.assertEqual(attempt.request_id, "next")
        manager.on_goal_response(attempt.attempt_id, True)
        manager.on_result(attempt.attempt_id, NavigationOutcome.FAILED)
        for kind in ("failure", "staff_alert"):
            self.assertEqual(sum(e["event_type"] == kind and e["request_id"] == "next"
                                 for e in manager.events), 1)
        costs.costs["room_1"] = PathCost(CostStatus.KNOWN, 2)
        self.assertEqual(manager.dispatch().request_id, "first")

    def test_timeout_reserves_goal_until_terminal_and_spends_one_attempt(self):
        clock = ManualClock()
        nav = MockNavigation()
        manager = TaskManager(nav, MockPathCosts(), clock=clock, run_id="test",
                              policy=PolicyConfig(mode="fixed_order", attempt_timeout_s=8,
                                                  retry_cooldown_s=1, max_attempts=2))
        manager.set_readiness(True, "owner")
        manager.add(DeliveryRequest("blocked", "room_2", 3, 0))
        manager.add(DeliveryRequest("clear", "room_1", 1, 0))
        for number in (1, 2):
            attempt = manager.dispatch()
            self.assertEqual(attempt.request_id, "blocked")
            clock.advance(8)
            manager.tick()
            manager.on_goal_response(attempt.attempt_id, True)
            manager.on_cancel_response(attempt.attempt_id, True)
            self.assertIsNone(manager.dispatch())
            self.assertEqual(nav.cancel_requested.count(attempt.attempt_id), 1)
            self.assertEqual(manager.attempts_of("blocked"), number)
            manager.on_result(attempt.attempt_id, NavigationOutcome.CANCELLED)
            clock.advance(1)
        self.assertEqual(manager.state_of("blocked").value, "FAILED")
        self.assertEqual(manager.dispatch().request_id, "clear")

    def test_readiness_loss_preserves_request_for_next_grant(self):
        clock = ManualClock()
        manager = TaskManager(MockNavigation(), MockPathCosts(), clock=clock, run_id="test",
                              policy=PolicyConfig(mode="fixed_order"))
        manager.set_readiness(True, "owner")
        manager.add(DeliveryRequest("interrupted", "room_1", 3, 0))
        attempt = manager.dispatch()
        manager.on_goal_response(attempt.attempt_id, True)
        manager.set_readiness(False)
        manager.on_result(attempt.attempt_id, NavigationOutcome.CANCELLED)
        clock.advance(manager.policy.retry_cooldown_s)
        self.assertIsNone(manager.dispatch())
        manager.set_readiness(True, "new-owner")
        self.assertEqual(manager.dispatch().request_id, "interrupted")
