"""Requests, path-cost estimates and navigation identifiers."""

from dataclasses import dataclass
from enum import Enum
import math
from typing import Optional


def nonempty_string(value: object) -> bool:
    return isinstance(value, str) and bool(value.strip())


def nonnegative_number(value: object) -> bool:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        return False
    try:
        return math.isfinite(value) and value >= 0
    except OverflowError:
        return False


@dataclass(frozen=True)
class DeliveryRequest:
    request_id: str
    destination_id: str
    priority: int
    created_at: float

    def __post_init__(self) -> None:
        if not nonempty_string(self.request_id):
            raise ValueError("request_id must be a nonempty string")
        if not nonempty_string(self.destination_id):
            raise ValueError("destination_id must be a nonempty string")
        if type(self.priority) is not int or self.priority not in (1, 2, 3):
            raise ValueError("priority must be an integer from 1 to 3")
        if not nonnegative_number(self.created_at):
            raise ValueError("created_at must be finite nonnegative run seconds")


class CostStatus(str, Enum):
    KNOWN = "KNOWN"
    UNKNOWN = "UNKNOWN"
    UNAVAILABLE = "UNAVAILABLE"


@dataclass(frozen=True)
class PathCost:
    status: CostStatus
    value: Optional[float] = None

    def __post_init__(self) -> None:
        if not isinstance(self.status, CostStatus):
            raise ValueError("status must be a CostStatus")
        if self.status == CostStatus.KNOWN:
            if not nonnegative_number(self.value):
                raise ValueError("known path cost must be finite and nonnegative")
        elif self.value is not None:
            raise ValueError("unknown/unavailable costs cannot carry a value")


class RequestState(str, Enum):
    PENDING = "PENDING"
    POSTPONED = "POSTPONED"
    DISPATCHING = "DISPATCHING"
    ACTIVE = "ACTIVE"
    CANCELLING = "CANCELLING"
    DELIVERED = "DELIVERED"
    FAILED = "FAILED"
    REJECTED = "REJECTED"
    CANCELLED = "CANCELLED"


class NavigationOutcome(str, Enum):
    SUCCEEDED = "SUCCEEDED"
    FAILED = "FAILED"
    CANCELLED = "CANCELLED"


@dataclass(frozen=True)
class NavigationAttempt:
    run_id: str
    request_id: str
    attempt_id: str
    ownership_id: str
    destination_id: str
