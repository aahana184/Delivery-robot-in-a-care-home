"""Run three mock arrivals: python3 -m task_manager.demo."""

import json
from typing import List

from .core import TaskManager
from .models import CostStatus, DeliveryRequest, NavigationOutcome, PathCost
from .mocks import ManualClock, MockNavigation, MockPathCosts


def run_demo() -> List[dict]:
    clock = ManualClock()
    costs = MockPathCosts({
        "room_1": PathCost(CostStatus.KNOWN, 2),
        "room_2": PathCost(CostStatus.KNOWN, 10),
        "room_3": PathCost(CostStatus.KNOWN, 5),
    })
    manager = TaskManager(MockNavigation(), costs, clock=clock, run_id="demo")
    manager.set_readiness(True, "mock-delivery-owner")
    for room, priority in ((3, 2), (1, 2), (2, 3)):
        manager.add(DeliveryRequest(f"delivery-{room}", f"room_{room}", priority, 0))
    arrivals = []
    for duration in (2, 3, 4):
        attempt = manager.dispatch()
        manager.on_goal_response(attempt.attempt_id, True)
        clock.advance(duration)
        manager.on_result(attempt.attempt_id, NavigationOutcome.SUCCEEDED)
        arrivals.append({
            "mode": "mock", "request_id": attempt.request_id,
            "destination_id": attempt.destination_id, "attempt_id": attempt.attempt_id,
            "state": manager.state_of(attempt.request_id).value,
            "completed_at": clock(),
        })
    return arrivals


def main() -> None:
    for arrival in run_demo():
        print(json.dumps(arrival, sort_keys=True))


if __name__ == "__main__":
    main()
