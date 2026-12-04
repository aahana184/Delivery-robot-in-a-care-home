"""Policy configuration and detector input; no ROS or simulator dependencies."""
from dataclasses import dataclass
from enum import Enum
from .models import nonempty_string, nonnegative_number


@dataclass(frozen=True)
class PolicyConfig:
    mode: str = 'adaptive'
    blockage_threshold_s: float = 20.0
    retry_cooldown_s: float = 20.0
    max_attempts: int = 3
    request_timeout_s: float = 300.0
    attempt_timeout_s: float = 180.0
    enforce_adaptive_attempt_timeout: bool = False

    def __post_init__(self):
        if self.mode not in ('adaptive', 'baseline', 'fixed_order'):
            raise ValueError('policy mode must be adaptive, baseline or fixed_order')
        for value in (self.blockage_threshold_s, self.retry_cooldown_s,
                      self.request_timeout_s, self.attempt_timeout_s):
            if not nonnegative_number(value) or value <= 0:
                raise ValueError('policy durations must be positive finite seconds')
        if type(self.max_attempts) is not int or self.max_attempts < 1:
            raise ValueError('max_attempts must be a positive integer')


class BlockageStatus(str, Enum):
    BLOCKED = 'BLOCKED'
    CLEAR = 'CLEAR'
    PROGRESS = 'PROGRESS'
    UNKNOWN = 'UNKNOWN'


@dataclass(frozen=True)
class BlockageObservation:
    run_id: str
    attempt_id: str
    destination_id: str
    ownership_id: str
    observation_id: str
    timestamp: float
    valid_until: float
    status: BlockageStatus
    source: str = 'detector'

    def __post_init__(self):
        for value in (self.run_id, self.attempt_id, self.destination_id,
                      self.ownership_id, self.observation_id, self.source):
            if not nonempty_string(value):
                raise ValueError('observation identifiers/source must be nonempty strings')
        if (not nonnegative_number(self.timestamp) or not nonnegative_number(self.valid_until)
                or self.valid_until < self.timestamp):
            raise ValueError('observation times must be finite, nonnegative and ordered')
        if not isinstance(self.status, BlockageStatus):
            raise ValueError('observation status must be a BlockageStatus')


class FailureReason(str, Enum):
    BLOCKED = 'BLOCKED'
    NO_PATH = 'NO_PATH'
    NAVIGATION_TIMEOUT = 'NAVIGATION_TIMEOUT'
    INVALID_GOAL = 'INVALID_GOAL'
    CONFIGURATION = 'CONFIGURATION'
    UNKNOWN = 'UNKNOWN'

    @property
    def retryable(self):
        return self in (self.BLOCKED, self.NO_PATH, self.NAVIGATION_TIMEOUT)
