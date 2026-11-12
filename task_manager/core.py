"""Explicit, nonpreemptive delivery scheduler. Serialize calls in an adapter."""

import json
from typing import Callable, Dict, List, Mapping, Optional, Set, Tuple

from .models import (
    CostStatus, DeliveryRequest, NavigationAttempt, NavigationOutcome, PathCost,
    RequestState, nonempty_string, nonnegative_number,
)
from .ports import Navigation, PathCostProvider


class TaskManager:
    def __init__(self, navigation: Navigation, path_costs: PathCostProvider, *,
                 clock: Callable[[], float], run_id: str) -> None:
        if not nonempty_string(run_id):
            raise ValueError("run_id must be a nonempty string")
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
        self._now()
        self._emit("run_started", details={"policy": "priority_path_cost"})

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
        self._requests[request.request_id] = request
        self._emit("request_accepted", request.request_id, details={
            "destination_id": request.destination_id,
            "priority": request.priority, "created_at": request.created_at,
        })
        self._transition(request.request_id, RequestState.PENDING, "admitted")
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
            self.cancel(self._active.request_id)

    def dispatch(self) -> Optional[NavigationAttempt]:
        """Submit at most one eligible request; never waits or automatically retries."""
        self._now()
        if not self._ready or self._active is not None:
            return None
        candidates = []
        for request in self.pending:
            cost = self._path_costs.get_cost(request.destination_id)
            if not isinstance(cost, PathCost):
                raise TypeError("path-cost provider must return PathCost")
            if cost.status != CostStatus.UNAVAILABLE:
                candidates.append((request, cost))
        if not candidates:
            self._emit("decision", details={"decision": "WAIT", "reason": "no_eligible_request"})
            return None
        request, cost = min(candidates, key=lambda pair: (
            -pair[0].priority, pair[1].status != CostStatus.KNOWN,
            pair[1].value if pair[1].value is not None else float("inf"),
            pair[0].created_at, pair[0].request_id,
        ))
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
        self._accepted = False
        self._cancel_sent = False
        self._cancel_response = None
        self._emit("decision", attempt=attempt, details={
            "decision": "CONTINUE", "reason": "selected",
            "policy": "priority_path_cost", "priority": request.priority,
            "cost_status": cost.status.value, "cost": cost.value,
        })
        self._transition(request.request_id, RequestState.DISPATCHING, "submitted")
        self._emit("goal_submitted", attempt=attempt, details={
            "destination_id": attempt.destination_id,
            "ownership_id": attempt.ownership_id,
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
            self._transition(attempt.request_id, RequestState.REJECTED, "goal_rejected")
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
                  reason: str = "") -> bool:
        self._now()
        attempt = self._matching(attempt_id)
        if attempt is None or not self._accepted:
            return False
        if not isinstance(outcome, NavigationOutcome) or not isinstance(reason, str):
            raise ValueError("result requires a NavigationOutcome and string reason")
        state = {
            NavigationOutcome.SUCCEEDED: RequestState.DELIVERED,
            NavigationOutcome.FAILED: RequestState.FAILED,
            NavigationOutcome.CANCELLED: RequestState.CANCELLED,
        }[outcome]
        self._emit("navigation_result", attempt=attempt,
                   details={"outcome": outcome.value, "reason": reason})
        if outcome == NavigationOutcome.CANCELLED:
            self._emit("cancellation_confirmed", attempt=attempt)
        self._transition(attempt.request_id, state, reason or outcome.value)
        self._release()
        return True

    def cancel(self, request_id: str) -> bool:
        self._now()
        state = self._states.get(request_id)
        if state == RequestState.PENDING:
            self._transition(request_id, RequestState.CANCELLED, "cancelled_before_dispatch")
            return True
        if state not in (RequestState.DISPATCHING, RequestState.ACTIVE):
            return False
        attempt = self._active
        self._transition(request_id, RequestState.CANCELLING, "cancellation_requested")
        self._emit("cancellation_requested", attempt=attempt)
        if self._accepted:
            self._send_cancel(attempt)
        return True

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
