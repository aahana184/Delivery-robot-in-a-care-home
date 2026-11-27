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
