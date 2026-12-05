"""Explicit, nonpreemptive delivery scheduler. Serialize calls in an adapter."""

import json
from dataclasses import asdict
from typing import Callable, Dict, List, Mapping, Optional, Set, Tuple

from .experiment_logger import ExperimentLogger
from .models import (
    CostStatus, DeliveryRequest, NavigationAttempt, NavigationOutcome, PathCost,
    RequestState, nonempty_string, nonnegative_number,
)
from .ports import Navigation, PathCostProvider
from .policy import PolicyConfig, BlockageObservation, BlockageStatus, FailureReason


class TaskManager:
    def __init__(self, navigation: Navigation, path_costs: PathCostProvider, *,
                 clock: Callable[[], float], run_id: str,
                 policy: Optional[PolicyConfig] = None, logger: Optional[ExperimentLogger] = None) -> None:
        if not nonempty_string(run_id):
            raise ValueError("run_id must be a nonempty string")
        self.policy = policy if policy is not None else PolicyConfig(mode="baseline")
        if not isinstance(self.policy, PolicyConfig):
            raise TypeError("policy must be a PolicyConfig")
        self._admitted_at = {}
        self._fixed_costs = {}
        self._fixed_head = None
        self._attempts = {}
        self._eligible_at = {}
        self._terminal_alerts = set()
        self._cancel_reason = ""
        self._blocked_since = None
        self._blocked_until = None
        self._last_observation = -1.0
        self._observation_ids = set()
        self._attempt_started = 0.0
        self._waiting = False
        self._navigation = navigation
        self._path_costs = path_costs
        self._clock = clock
        self.run_id = run_id
        self._timestamp: Optional[float] = None
        self._clock_invalid = False
        self._requests: Dict[str, DeliveryRequest] = {}
        self._states: Dict[str, RequestState] = {}
        self._active: Optional[NavigationAttempt] = None
        self._accepted = False
        self._cancel_sent = False
        self._cancel_response: Optional[bool] = None
        self._alerted: Set[Tuple[str, str, str]] = set()
        self._ready = False
        self._ownership_id: Optional[str] = None
        self._attempt_count = 0
        self._sequence = 0
        self.events: List[dict] = []
        self.logger = logger
        self._now()
        self._emit("run_started", details={"policy": "priority_path_cost",
                                           "policy_config": asdict(self.policy)})

    @property
    def active(self) -> Optional[NavigationAttempt]:
        """The reserved attempt, including submission and cancellation phases."""
        return self._active

    @property
    def pending(self) -> Tuple[DeliveryRequest, ...]:
        """Pending requests in admission order; dispatch computes selection."""
        return tuple(r for r in self._requests.values()
                     if self._states[r.request_id] == RequestState.PENDING)

    def state_of(self, request_id: str) -> RequestState:
        return self._states[request_id]

    def add(self, request: DeliveryRequest) -> bool:
        """Admit once; return False for an exact duplicate, reject conflicts."""
        self._now()
        if not isinstance(request, DeliveryRequest):
            raise TypeError("request must be a DeliveryRequest")
        existing = self._requests.get(request.request_id)
        if existing is not None:
            if existing == request:
                self._emit("request_duplicate", request.request_id)
                return False
            self._emit("request_rejected", request.request_id,
                       details={"reason": "conflicting_request_id"})
            raise ValueError("request_id already exists with different fields")
        if request.created_at > self._timestamp:
            self._emit("request_rejected", request.request_id,
                       details={"reason": "future_creation_time"})
            raise ValueError("request was created in the future")
        if self.policy.mode == "fixed_order":
            cost = self._path_costs.get_cost(request.destination_id)
            if not isinstance(cost, PathCost):
                raise TypeError("path-cost provider must return PathCost")
            self._fixed_costs[request.request_id] = cost
        self._requests[request.request_id] = request
        self._admitted_at[request.request_id] = self._timestamp
        self._attempts[request.request_id] = 0
        self._emit("request_accepted", request.request_id, details={
            "destination_id": request.destination_id,
            "priority": request.priority, "created_at": request.created_at,
        })
        self._transition(request.request_id, RequestState.PENDING, "admitted")
        if self.policy.mode == "fixed_order":
            self._emit("admission_cost", request.request_id, details={
                "cost_status": cost.status.value, "cost": cost.value,
            })
        return True

    def set_readiness(self, ready: bool, ownership_id: Optional[str] = None) -> None:
        """Apply a mission-controller grant, or pause and cancel active work."""
        self._now()
        if type(ready) is not bool:
            raise ValueError("ready must be a boolean")
        if ready and not nonempty_string(ownership_id):
            raise ValueError("delivery readiness requires an ownership_id")
        if self._active and ready and ownership_id != self._active.ownership_id:
            raise ValueError("cannot transfer ownership before terminal confirmation")
        self._ready = ready
        if ready:
            self._ownership_id = ownership_id
        elif self._active is None:
            self._ownership_id = None
        self._emit("ownership_changed", details={
            "ready": ready, "ownership_id": self._ownership_id,
        })
        if not ready and self._active:
            if self.policy.mode != "baseline":
                self._request_cancel("readiness_revoked")
            else:
                self.cancel(self._active.request_id)

    @staticmethod
    def _selection_key(pair):
        return (
            -pair[0].priority, pair[1].status != CostStatus.KNOWN,
            pair[1].value if pair[1].value is not None else float("inf"),
            pair[0].created_at, pair[0].request_id,
        )

    def dispatch(self) -> Optional[NavigationAttempt]:
        """Scheduling point: maintain policy timers and submit at most one goal."""
        self.tick()
        if not self._ready or self._active is not None:
            return None
        candidates = []
        requests = self.pending
        if self.policy.mode == "adaptive":
            requests = tuple(r for r in self._requests.values() if self._states[r.request_id]
                             in (RequestState.PENDING, RequestState.POSTPONED))
        if self.policy.mode == "fixed_order" and requests:
            requests = sorted(requests, key=lambda r: self._selection_key(
                (r, self._fixed_costs[r.request_id])))
            if self._fixed_head in {r.request_id for r in requests}:
                requests.sort(key=lambda r: r.request_id != self._fixed_head)
            head = requests[0]
            if self._fixed_head != head.request_id:
                self._fixed_head = head.request_id
                self._emit("fixed_order", head.request_id, details={
                    "order": [r.request_id for r in requests],
                })
        for request in requests:
            if (self._states[request.request_id] == RequestState.POSTPONED
                    and self._timestamp < self._eligible_at[request.request_id]):
                continue
            cost = self._path_costs.get_cost(request.destination_id)
            if not isinstance(cost, PathCost):
                raise TypeError("path-cost provider must return PathCost")
            if self.policy.mode == "adaptive":
                self._emit("reassessment", request.request_id, details={"cost_status": cost.status.value})
                if cost.status == CostStatus.UNAVAILABLE:
                    self._postpone(request.request_id, "path_unavailable")
                    continue
                if self._states[request.request_id] == RequestState.POSTPONED:
                    self._transition(request.request_id, RequestState.PENDING, "reassessment_eligible")
            if cost.status == CostStatus.UNAVAILABLE:
                continue
            candidates.append((request, cost))
            if self.policy.mode == "fixed_order":
                if self._timestamp < self._eligible_at.get(request.request_id, 0):
                    return None
                self._fixed_head = request.request_id
                break
        if not candidates:
            if not self._waiting and (requests or self.policy.mode == "baseline"):
                self._emit("decision", details={"decision": "WAIT", "reason": "no_eligible_request"})
                if self.policy.mode == "adaptive":
                    self._emit("waiting_started", details={"reason": "cooldown_or_unavailable"})
                self._waiting = True
            return None
        request, cost = min(candidates, key=self._selection_key)
        while True:
            self._attempt_count += 1
            attempt_id = f"{self.run_id}/navigation/{self._attempt_count}"
            if attempt_id not in self._requests:
                break
        attempt = NavigationAttempt(
            self.run_id, request.request_id,
            attempt_id,
            self._ownership_id, request.destination_id,
        )
        self._active = attempt
        self._attempts[request.request_id] += 1
        self._attempt_started = self._timestamp
        self._waiting = False
        self._accepted = False
        self._cancel_sent = False
        self._cancel_response = None
        self._emit("decision", attempt=attempt, details={
            "decision": "CONTINUE", "reason": "selected",
            "policy": "priority_path_cost", "priority": request.priority,
            "destination_id": request.destination_id,
            "selection_order": "priority_desc_cost_asc_created_at_request_id",
            "cost_status": cost.status.value, "cost": cost.value,
        })
        self._transition(request.request_id, RequestState.DISPATCHING, "submitted")
        self._emit("goal_submitted", attempt=attempt, details={
            "destination_id": attempt.destination_id,
            "ownership_id": attempt.ownership_id,
            "attempt_number": self._attempts[request.request_id],
        })
        try:
            self._navigation.submit(attempt)
        except Exception as exc:
            self._transport_error(attempt, "submit", exc)
        return attempt

    def on_goal_response(self, attempt_id: str, accepted: bool) -> bool:
        self._now()
        attempt = self._matching(attempt_id)
        if attempt is None or self._accepted:
            return False
        if type(accepted) is not bool:
            raise ValueError("accepted must be a boolean")
        if not accepted:
            self._emit("goal_rejected", attempt=attempt)
            if self._cancel_reason == "request_timeout":
                self._fail(attempt.request_id, "request_timeout")
            else:
                self._transition(attempt.request_id, RequestState.REJECTED, "goal_rejected")
                if self.policy.mode != "baseline":
                    self._request_alert(attempt.request_id, "goal_rejected")
            self._release()
        else:
            self._accepted = True
            self._emit("goal_accepted", attempt=attempt)
            if self.state_of(attempt.request_id) == RequestState.CANCELLING:
                self._send_cancel(attempt)
            else:
                self._transition(attempt.request_id, RequestState.ACTIVE, "goal_accepted")
        return True

    def on_feedback(self, attempt_id: str, feedback: Mapping) -> bool:
        self._now()
        attempt = self._matching(attempt_id)
        if attempt is None or not self._accepted:
            return False
        data = json.loads(json.dumps(dict(feedback), allow_nan=False))
        self._emit("navigation_feedback", attempt=attempt, details=data)
        return True

    def on_cancel_response(self, attempt_id: str, accepted: bool) -> bool:
        """Record a cancellation acknowledgement without treating it as terminal."""
        self._now()
        attempt = self._matching(attempt_id)
        if attempt is None or not self._cancel_sent or self._cancel_response is not None:
            return False
        if type(accepted) is not bool:
            raise ValueError("accepted must be a boolean")
        self._cancel_response = accepted
        self._emit("cancellation_response", attempt=attempt, details={"accepted": accepted})
        if not accepted:
            self._alert_once(attempt, "cancellation_rejected", "cancel",
                             "The goal may still be running")
        return True

    def on_transport_error(self, attempt_id: str, operation: str, reason: str) -> bool:
        """Report an asynchronous timeout/error while retaining the reservation."""
        self._now()
        attempt = self._matching(attempt_id)
        if attempt is None:
            return False
        if operation not in ("submit", "cancel", "result") or not isinstance(reason, str):
            raise ValueError("transport errors require submit/cancel/result and a string reason")
        self._alert_once(attempt, "navigation_transport_uncertain", operation, reason)
        return True

    def on_result(self, attempt_id: str, outcome: NavigationOutcome,
                  reason: str = "", *, failure: FailureReason = FailureReason.UNKNOWN) -> bool:
        self._now()
        attempt = self._matching(attempt_id)
        if attempt is None or not self._accepted:
            return False
        if (not isinstance(outcome, NavigationOutcome) or not isinstance(reason, str)
                or not isinstance(failure, FailureReason)):
            raise ValueError("result requires a NavigationOutcome and string reason")
        state = {
            NavigationOutcome.SUCCEEDED: RequestState.DELIVERED,
            NavigationOutcome.FAILED: RequestState.FAILED,
            NavigationOutcome.CANCELLED: RequestState.CANCELLED,
        }[outcome]
        self._emit("navigation_result", attempt=attempt,
                   details={"outcome": outcome.value, "reason": reason, "failure": failure.value})
        if outcome == NavigationOutcome.CANCELLED:
            self._emit("cancellation_confirmed", attempt=attempt)
        if self.policy.mode == "adaptive":
            request_id = attempt.request_id
            timed_out = self._timestamp >= self._admitted_at[request_id]+self.policy.request_timeout_s
            if outcome == NavigationOutcome.SUCCEEDED:
                self._transition(request_id, RequestState.DELIVERED, reason or outcome.value)
                self._emit("completion", attempt=attempt, details={"late": timed_out})
            elif timed_out or self._cancel_reason == "request_timeout":
                self._fail(request_id, "request_timeout")
            elif ((outcome == NavigationOutcome.CANCELLED and self._cancel_reason
                   in ("persistent_blockage", "readiness_revoked", "attempt_timeout"))
                  or (outcome == NavigationOutcome.FAILED and failure.retryable
                      and self._cancel_reason != "user_cancel")):
                self._postpone(request_id, failure.value if outcome == NavigationOutcome.FAILED
                               else self._cancel_reason)
            else:
                self._transition(request_id, state, reason or failure.value)
                if state == RequestState.FAILED:
                    self._emit("failure", attempt=attempt, details={"reason": reason or failure.value})
                    self._request_alert(request_id, reason or failure.value)
        elif (self.policy.mode == "fixed_order" and outcome != NavigationOutcome.SUCCEEDED
              and (self._cancel_reason == "request_timeout" or
                   self._timestamp >= self._admitted_at[attempt.request_id] + self.policy.request_timeout_s)):
            self._fail(attempt.request_id, "request_timeout")
        elif (self.policy.mode == "fixed_order" and outcome != NavigationOutcome.SUCCEEDED
              and ((outcome == NavigationOutcome.CANCELLED and self._cancel_reason
                    in ("attempt_timeout", "readiness_revoked")) or
                   (outcome == NavigationOutcome.FAILED and failure.retryable
                    and self._cancel_reason != "user_cancel"))):
            if self._attempts[attempt.request_id] >= self.policy.max_attempts:
                self._fail(attempt.request_id, "attempt_budget_exhausted")
            else:
                self._eligible_at[attempt.request_id] = self._timestamp + self.policy.retry_cooldown_s
                self._transition(attempt.request_id, RequestState.PENDING, "retry_same_request")
        elif self.policy.mode == "fixed_order" and state == RequestState.FAILED:
            self._fail(attempt.request_id, reason or failure.value)
        else:
            self._transition(attempt.request_id, state, reason or outcome.value)
        self._release()
        return True

    def cancel(self, request_id: str) -> bool:
        self._now()
        state = self._states.get(request_id)
        if state in (RequestState.PENDING, RequestState.POSTPONED):
            self._transition(request_id, RequestState.CANCELLED, "cancelled_before_dispatch")
            return True
        if self.policy.mode != "baseline" and state == RequestState.CANCELLING:
            if self._cancel_reason != "request_timeout":
                self._cancel_reason = "user_cancel"
            return True
        if state not in (RequestState.DISPATCHING, RequestState.ACTIVE):
            return False
        attempt = self._active
        self._cancel_reason = "user_cancel"
        self._transition(request_id, RequestState.CANCELLING, "cancellation_requested")
        self._emit("cancellation_requested", attempt=attempt)
        if self._accepted:
            self._send_cancel(attempt)
        return True

    def attempts_of(self, request_id: str) -> int:
        return self._attempts[request_id]

    def tick(self) -> None:
        """Nonblocking timer maintenance; never queries paths or submits a goal."""
        self._now()
        if self.policy.mode == "baseline":
            return
        for request_id, state in tuple(self._states.items()):
            if state not in (RequestState.PENDING, RequestState.POSTPONED,
                             RequestState.DISPATCHING, RequestState.ACTIVE, RequestState.CANCELLING):
                continue
            if self._timestamp >= self._admitted_at[request_id]+self.policy.request_timeout_s:
                if self._active and self._active.request_id == request_id:
                    self._request_cancel("request_timeout")
                    self._request_alert(request_id, "request_timeout")
                else:
                    self._fail(request_id, "request_timeout")
        if (self._active and (self.policy.mode == "fixed_order" or self.policy.enforce_adaptive_attempt_timeout)
                and self._timestamp - self._attempt_started >= self.policy.attempt_timeout_s):
            self._request_cancel("attempt_timeout")
        if self.policy.mode == "fixed_order":
            return
        self._expire_blockage()
        if (self._active and self.state_of(self._active.request_id) == RequestState.ACTIVE
                and self._blocked_since is not None
                and self._timestamp-self._blocked_since >= self.policy.blockage_threshold_s):
            self._request_cancel("persistent_blockage")

    def on_blockage(self, observation: BlockageObservation) -> bool:
        self._now()
        if not isinstance(observation, BlockageObservation):
            raise TypeError("expected BlockageObservation")
        a = self._matching(observation.attempt_id)
        if (self.policy.mode != "adaptive" or a is None or not self._accepted
                or self.state_of(a.request_id) != RequestState.ACTIVE
                or observation.run_id != self.run_id
                or observation.ownership_id != a.ownership_id
                or observation.destination_id != a.destination_id
                or observation.timestamp > self._timestamp
                or observation.timestamp < self._attempt_started
                or observation.timestamp <= self._last_observation
                or observation.valid_until <= self._timestamp
                or observation.observation_id in self._observation_ids):
            return False
        self._expire_blockage()
        self._last_observation = observation.timestamp
        self._observation_ids.add(observation.observation_id)
        self._emit("blockage_observed", attempt=a, details={
            "observation_id": observation.observation_id, "source": observation.source,
            "status": observation.status.value, "observed_at": observation.timestamp,
            "valid_until": observation.valid_until})
        if observation.status == BlockageStatus.BLOCKED:
            if self._blocked_since is None:
                self._blocked_since = observation.timestamp
                self._emit("blockage_detected", attempt=a)
                self._emit("waiting_started", attempt=a, details={"reason": "blockage_grace"})
            self._blocked_until = observation.valid_until
        else:
            if self._blocked_since is not None:
                self._emit("blockage_cleared" if observation.status != BlockageStatus.UNKNOWN
                           else "blockage_unknown", attempt=a,
                           details={"status": observation.status.value})
            self._blocked_since = self._blocked_until = None
        return True

    def _expire_blockage(self) -> None:
        if self._blocked_until is not None and self._timestamp >= self._blocked_until:
            self._emit("blockage_expired", attempt=self._active)
            self._blocked_since = self._blocked_until = None

    def _request_cancel(self, reason: str) -> None:
        a = self._active
        if self.state_of(a.request_id) == RequestState.CANCELLING:
            if reason == "request_timeout":
                self._cancel_reason = reason
            return
        self._cancel_reason = reason
        self._transition(a.request_id, RequestState.CANCELLING, reason)
        self._emit("cancellation_requested", attempt=a, details={"reason": reason})
        if self._accepted:
            self._send_cancel(a)

    def _postpone(self, request_id: str, reason: str) -> None:
        if self._attempts[request_id] >= self.policy.max_attempts:
            self._fail(request_id, "attempt_budget_exhausted")
            return
        due = self._timestamp+self.policy.retry_cooldown_s
        self._eligible_at[request_id] = due
        self._transition(request_id, RequestState.POSTPONED, reason)
        self._emit("request_postponed", request_id, attempt=(self._active if self._active
                   and self._active.request_id == request_id else None), details={
                       "reason": reason, "next_eligible_at": due,
                       "priority": self._requests[request_id].priority})

    def _request_alert(self, request_id: str, reason: str) -> None:
        if request_id in self._terminal_alerts:
            return
        self._terminal_alerts.add(request_id)
        self._emit("staff_alert", request_id, attempt=(self._active if self._active
                   and self._active.request_id == request_id else None), details={
                       "reason": reason, "severity": "error",
                       "suggested_action": "Review request; reconcile any reserved goal before handover"})

    def _fail(self, request_id: str, reason: str) -> None:
        self._transition(request_id, RequestState.FAILED, reason)
        self._emit("failure", request_id, attempt=(self._active if self._active
                   and self._active.request_id == request_id else None), details={"reason": reason})
        self._request_alert(request_id, reason)

    def _send_cancel(self, attempt: NavigationAttempt) -> None:
        if self._cancel_sent:
            return
        self._cancel_sent = True
        try:
            self._navigation.cancel(attempt.attempt_id)
        except Exception as exc:
            self._transport_error(attempt, "cancel", exc)

    def _matching(self, attempt_id: str) -> Optional[NavigationAttempt]:
        if self._active and self._active.attempt_id == attempt_id:
            return self._active
        return None

    def _release(self) -> None:
        self._cancel_reason = ""
        self._blocked_since = self._blocked_until = None
        self._last_observation = -1.0
        self._observation_ids.clear()
        self._active = None
        self._accepted = False
        self._cancel_sent = False
        self._cancel_response = None
        if not self._ready:
            self._ownership_id = None

    def _transport_error(self, attempt: NavigationAttempt, operation: str,
                         error: Exception) -> None:
        self.on_transport_error(attempt.attempt_id, operation, str(error))

    def _alert_once(self, attempt: NavigationAttempt, reason: str, operation: str,
                    message: str) -> None:
        key = (attempt.attempt_id, reason, operation)
        if key in self._alerted:
            return
        self._alerted.add(key)
        self._emit("staff_alert", attempt=attempt, details={
            "reason": reason, "operation": operation, "message": message,
            "severity": "error",
            "suggested_action": "Reconcile the goal; keep navigation ownership reserved",
        })

    def _transition(self, request_id: str, state: RequestState, reason: str) -> None:
        old = self._states.get(request_id)
        self._states[request_id] = state
        attempt = self._active if self._active and self._active.request_id == request_id else None
        self._emit("state_changed", request_id, attempt=attempt, details={
            "old_state": old.value if old else None, "new_state": state.value,
            "reason": reason,
        })

    def _now(self) -> None:
        if self._clock_invalid:
            raise ValueError("run clock invalidated; reconcile navigation externally and start a new run")
        now = self._clock()
        if not nonnegative_number(now):
            self._clock_invalid = True
            raise ValueError("clock must return finite nonnegative seconds")
        if self._timestamp is not None and now < self._timestamp:
            self._clock_invalid = True
            raise ValueError("clock moved backwards; end this run before starting a new one")
        self._timestamp = now

    def _emit(self, event_type: str, request_id: Optional[str] = None, *,
              attempt: Optional[NavigationAttempt] = None,
              details: Optional[dict] = None) -> None:
        self._sequence += 1
        self.events.append({
            "schema_version": 1, "run_id": self.run_id, "source": "task_manager",
            "sequence": self._sequence, "timestamp": self._timestamp,
            "event_type": event_type,
            "request_id": attempt.request_id if attempt else request_id,
            "attempt_id": attempt.attempt_id if attempt else None,
            "details": details if details is not None else {},
        })
        if self.logger is not None:
            self.logger.write_event(self.events[-1])
