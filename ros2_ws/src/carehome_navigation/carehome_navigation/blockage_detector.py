"""Progress-based blockage evidence for the task manager. No ROS imports.

The detector watches the active delivery attempt through the task manager's own
topics and reports, about once a second, whether the robot is still getting
closer to its destination:

- PROGRESS: within the last ``no_progress_s`` seconds the robot reached a new
  best (by at least ``progress_epsilon_m``) in either Nav2's route distance
  remaining or its straight-line distance to the destination.
- BLOCKED: no new best in either for ``no_progress_s`` seconds; or the robot got
  within ``near_m`` of the destination in a straight line and then moved
  ``retreat_m`` further away again (it reached the doorway and turned back); or
  the route has grown far beyond the first one (a long detour). The last two
  catch a blocked doorway while Nav2 drives a detour through unmapped space,
  where the route distance keeps shrinking and would otherwise look like
  progress (seen on a third attempt at a blocked Room 2).

Two measures are used because each fails alone on a map that is still being
built: the route grows as walls are discovered even while the robot drives
toward the room (false stalls in replayed Room 3 runs), while straight-line
distance can briefly grow when the robot must go around something.
- UNKNOWN: no fresh feedback or no distance estimate yet.

It deliberately does not wait for Nav2 to fail: in the blocked-door tests Nav2
never gave up by itself. The task manager decides what to do with the evidence
(grace period, cancellation, postponement); this module only reports.

Observations follow the contract in docs/interfaces.md: one stream per attempt,
unique IDs, strictly increasing timestamps on the run clock, never before the
attempt became active, and a short ``valid_until`` that is refreshed every tick
so continuous BLOCKED evidence stays continuous.
"""
from dataclasses import dataclass
import math
import uuid

BLOCKED = 'BLOCKED'
PROGRESS = 'PROGRESS'
UNKNOWN = 'UNKNOWN'


def _positive(value):
    return (isinstance(value, (int, float)) and not isinstance(value, bool)
            and math.isfinite(value) and value > 0)


@dataclass(frozen=True)
class DetectorConfig:
    period_s: float = 1.0          # how often evidence is published (run seconds)
    validity_s: float = 3.0        # each observation's lifetime; must exceed period_s
    # Stall time before BLOCKED. 30 s, not 20: Nav2's own recoveries (clear costmap,
    # replan, spin) held a clear Room 3 delivery still for about 21 s in Gazebo.
    no_progress_s: float = 30.0
    progress_epsilon_m: float = 0.25   # improvement that counts as progress
    stale_feedback_s: float = 5.0  # feedback older than this gives UNKNOWN
    detour_ratio: float = 1.6      # route this many times the first estimate ...
    detour_margin_m: float = 3.0   # ... and at least this much longer gives BLOCKED
    near_m: float = 2.5            # straight-line distance that counts as "at the doorway"
    retreat_m: float = 1.5         # moving this much further away after that gives BLOCKED
    clock_margin_s: float = 0.1    # stamp slightly in the past so the receiver is never behind

    def __post_init__(self):
        for name in ('period_s', 'validity_s', 'no_progress_s', 'progress_epsilon_m',
                     'stale_feedback_s', 'detour_margin_m', 'near_m', 'retreat_m'):
            if not _positive(getattr(self, name)):
                raise ValueError('%s must be a positive finite number' % name)
        if not _positive(self.detour_ratio) or self.detour_ratio <= 1.0:
            raise ValueError('detour_ratio must be greater than 1')
        if not (isinstance(self.clock_margin_s, (int, float)) and math.isfinite(self.clock_margin_s)
                and 0 <= self.clock_margin_s < self.period_s):
            raise ValueError('clock_margin_s must be in [0, period_s)')
        if self.validity_s <= self.period_s:
            raise ValueError('validity_s must exceed period_s so evidence stays continuous')


class _Best:
    """Smallest value seen, improved only in steps of at least epsilon."""

    def __init__(self, epsilon):
        self.epsilon = epsilon
        self.value = None
        self.at = None

    def update(self, timestamp, value):
        if self.value is None or value <= self.value - self.epsilon:
            self.value, self.at = value, timestamp


class AttemptProgress:
    """Distance-to-go history for one navigation attempt."""

    def __init__(self, config, goal=None):
        self.config = config
        self.goal = goal           # (x, y) in the map frame, or None if unknown
        self.first = None          # first positive route-distance estimate
        self.route = _Best(config.progress_epsilon_m)
        self.straight = _Best(config.progress_epsilon_m)
        self.latest = None
        self.latest_straight = None
        self.feedback_at = None

    @property
    def best(self):
        return self.route.value

    def on_feedback(self, timestamp, distance, position=None):
        """Record one feedback sample. Non-positive or missing distances mean
        Nav2 has no plan yet; they still show the attempt is alive."""
        if self.feedback_at is None or timestamp >= self.feedback_at:
            self.feedback_at = timestamp
        if (self.goal is not None and position is not None
                and all(isinstance(v, (int, float)) and math.isfinite(v) for v in position)):
            self.latest_straight = math.hypot(position[0] - self.goal[0],
                                              position[1] - self.goal[1])
            self.straight.update(timestamp, self.latest_straight)
        if not _positive(distance):
            return
        self.latest = distance
        if self.first is None:
            self.first = distance
        self.route.update(timestamp, distance)

    def assess(self, now):
        """Return (status, reason) for the run-clock time ``now``."""
        c = self.config
        if self.feedback_at is None or now - self.feedback_at > c.stale_feedback_s:
            return UNKNOWN, 'no recent navigation feedback'
        if self.route.value is None:
            return UNKNOWN, 'no distance estimate yet'
        last_progress = max(t for t in (self.route.at, self.straight.at) if t is not None)
        stalled = now - last_progress
        if stalled >= c.no_progress_s:
            return BLOCKED, 'no progress for %.0f s (route best %.2f m, now %.2f m%s)' % (
                stalled, self.route.value, self.latest,
                '' if self.straight.value is None else ', straight-line best %.2f m'
                % self.straight.value)
        if (self.straight.value is not None and self.straight.value <= c.near_m
                and self.latest_straight >= self.straight.value + c.retreat_m):
            return BLOCKED, 'reached %.2f m from the destination, now %.2f m away' % (
                self.straight.value, self.latest_straight)
        if self.latest >= max(self.first * c.detour_ratio, self.first + c.detour_margin_m):
            return BLOCKED, 'route grew from %.2f m to %.2f m' % (self.first, self.latest)
        return PROGRESS, 'last improvement %.0f s ago' % stalled


class BlockageDetector:
    """Tracks the task manager's active attempt and produces observations."""

    def __init__(self, config=None, source='progress_detector', goals=None):
        """``goals`` maps destination labels to map-frame (x, y), the same poses
        the task manager navigates to; without them only route distance is used."""
        self.config = config or DetectorConfig()
        self.goals = dict(goals or {})
        if not isinstance(source, str) or not source:
            raise ValueError('source must be a nonempty string')
        self.source = source
        # Distinguishes detector processes: a restarted detector must not reuse
        # observation IDs the task manager has already seen for this attempt.
        self.instance = uuid.uuid4().hex[:8]
        self.run_id = None
        self.ownership_id = None
        self.ready = False
        self.attempt_id = None
        self.request_id = None
        self.destination_id = None
        self.active_since = None
        self.progress = None
        self.sequence = 0
        self.last_timestamp = None
        self.last_status = None
        self.last_reason = ''
        # Latest status per request, so statuses that arrive before the
        # ownership message (e.g. durable history on startup) are not lost.
        self._latest_status = {}

    # Inputs -----------------------------------------------------------------
    def on_ownership(self, run_id, ownership_id, ready):
        changed = run_id != self.run_id or ownership_id != self.ownership_id
        if changed or not ready:
            self._end_attempt()
        self.run_id, self.ownership_id, self.ready = run_id, ownership_id, bool(ready)
        if ready and (changed or self.attempt_id is None):
            for status in sorted(self._latest_status.values(), key=lambda s: s[5]):
                self._apply_status(*status)

    def on_status(self, run_id, request_id, destination_id, state, attempt_id, timestamp):
        previous = self._latest_status.get(request_id)
        if previous is None or timestamp >= previous[5]:
            self._latest_status[request_id] = (run_id, request_id, destination_id, state,
                                               attempt_id, timestamp)
        self._apply_status(run_id, request_id, destination_id, state, attempt_id, timestamp)

    def _apply_status(self, run_id, request_id, destination_id, state, attempt_id, timestamp):
        if run_id != self.run_id or not self.ready:
            return
        if state == 'ACTIVE' and attempt_id:
            if attempt_id != self.attempt_id:
                self._end_attempt()
                self.attempt_id, self.request_id = attempt_id, request_id
                self.destination_id = destination_id
                self.active_since = timestamp
                self.progress = AttemptProgress(self.config, self.goals.get(destination_id))
        elif attempt_id and attempt_id == self.attempt_id:
            self._end_attempt()   # CANCELLING, POSTPONED, DELIVERED, FAILED, ...

    def on_feedback(self, run_id, attempt_id, timestamp, distance, position=None):
        if run_id == self.run_id and attempt_id and attempt_id == self.attempt_id:
            self.progress.on_feedback(timestamp, distance, position)

    # Output -----------------------------------------------------------------
    def tick(self, now):
        """Return an observation dict for run-clock time ``now``, or None."""
        if not (self.ready and self.run_id and self.ownership_id and self.attempt_id):
            return None
        stamp = max(now - self.config.clock_margin_s, self.active_since)
        if self.last_timestamp is not None and stamp <= self.last_timestamp:
            return None   # clock paused or went backwards: never repeat a timestamp
        status, reason = self.progress.assess(stamp)
        self.sequence += 1
        self.last_timestamp = stamp
        self.last_status, self.last_reason = status, reason
        return {
            'run_id': self.run_id, 'attempt_id': self.attempt_id,
            'ownership_id': self.ownership_id, 'destination_id': self.destination_id,
            'observation_id': '%s-%s-%s-%d' % (self.source, self.instance, self.attempt_id,
                                               self.sequence),
            'source': self.source, 'timestamp': stamp,
            'valid_until': stamp + self.config.validity_s, 'status': status,
            'reason': reason, 'request_id': self.request_id,
        }

    def _end_attempt(self):
        self.attempt_id = self.request_id = self.destination_id = None
        self.active_since = None
        self.progress = None
        self.last_timestamp = None
        self.last_status = None
        self.last_reason = ''
