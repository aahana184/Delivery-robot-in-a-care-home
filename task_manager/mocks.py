"""Manually driven navigation and path costs for tests and demonstrations."""

from typing import Dict, List, Optional

from .models import CostStatus, NavigationAttempt, PathCost


class ManualClock:
    def __init__(self, value: float = 0) -> None:
        self.value = value

    def __call__(self) -> float:
        return self.value

    def advance(self, seconds: float) -> None:
        self.value += seconds


class MockPathCosts:
    def __init__(self, costs: Optional[Dict[str, PathCost]] = None) -> None:
        self.costs = dict(costs or {})

    def get_cost(self, destination_id: str) -> PathCost:
        return self.costs.get(destination_id, PathCost(CostStatus.UNKNOWN))


class MockNavigation:
    def __init__(self) -> None:
        self.submitted: List[NavigationAttempt] = []
        self.cancel_requested: List[str] = []

    def submit(self, attempt: NavigationAttempt) -> None:
        self.submitted.append(attempt)

    def cancel(self, attempt_id: str) -> None:
        self.cancel_requested.append(attempt_id)
