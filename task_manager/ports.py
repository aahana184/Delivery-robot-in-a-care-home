"""Ports for a later adapter; no ROS types or physical coordinates."""

from typing import Protocol

from .models import NavigationAttempt, PathCost


class Navigation(Protocol):
    def submit(self, attempt: NavigationAttempt) -> None:
        """Begin async submission; report acceptance/results to the manager."""
        ...

    def cancel(self, attempt_id: str) -> None:
        """Request cancellation; terminal confirmation arrives separately."""
        ...


class PathCostProvider(Protocol):
    def get_cost(self, destination_id: str) -> PathCost:
        """Return UNAVAILABLE for unresolved destinations; never block callbacks."""
        ...
