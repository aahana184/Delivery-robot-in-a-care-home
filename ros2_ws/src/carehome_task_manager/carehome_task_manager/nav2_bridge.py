"""Asynchronous Nav2 client logic; the node injects ROS message construction."""

from functools import partial
import time

from task_manager import NavigationOutcome, FailureReason


def classify_delivery_failure(status, code, message, *, mode="adaptive", retry_patience_exceeded=False):
    """Map typed Jazzy NavigateToPose aborts to delivery retry reasons."""
    if status == 6:  # action_msgs/GoalStatus.STATUS_ABORTED
        if code == 208:  # ComputePathToPose.Result.NO_VALID_PATH
            return FailureReason.NO_PATH
        if (mode == "fixed_order" or retry_patience_exceeded) and code == 104:  # FollowPath.Result.PATIENCE_EXCEEDED
            return FailureReason.NAVIGATION_TIMEOUT
    return FailureReason.UNKNOWN


class Nav2Bridge:
    def __init__(self, client, make_goal, *, audit=lambda *args: None,
                 changed=lambda: None, fault=lambda message: None,
                 steady_clock=time.monotonic, response_timeout=30.0, result_timeout=120.0,
                 classify_failure=None, policy_mode="adaptive", retry_patience_exceeded=False):
        self.classify_failure = (partial(classify_delivery_failure, mode=policy_mode,
                                         retry_patience_exceeded=retry_patience_exceeded)
                                 if classify_failure is None else classify_failure)
        self.client = client
        self.make_goal = make_goal
        self.audit = audit
        self.changed = changed
        self.fault = fault
        self.steady_clock = steady_clock
        self.response_timeout = response_timeout
        self.result_timeout = result_timeout
        self.manager = None  # bound after constructing the independent core
        self._handles = {}
        self._waiting = {}
        self._stopping = False

    @property
    def available(self):
        return not self._stopping and self.client.server_is_ready()

    def _current(self, attempt):
        return self.manager.active == attempt

    def submit(self, attempt):
        goal = self.make_goal(attempt)
        future = self.client.send_goal_async(
            goal, feedback_callback=lambda message: self._feedback(attempt, message))
        self._watch(future, attempt, "submit", self._accepted)

    def cancel(self, attempt_id):
        attempt = self.manager.active
        if attempt is None or attempt.attempt_id != attempt_id:
            return
        handle = self._handles[attempt_id]
        self._watch(handle.cancel_goal_async(), attempt, "cancel", self._cancelled)

    def _watch(self, future, attempt, operation, callback):
        timeout = self.result_timeout if operation == "result" else self.response_timeout
        key = (attempt.attempt_id, operation)
        self._waiting[key] = (self.steady_clock() + timeout, attempt)

        def done(completed):
            self._waiting.pop(key, None)
            if not self._current(attempt):
                return
            try:
                callback(attempt, completed.result())
            except Exception as exc:
                self._error(attempt, operation, str(exc))
            finally:
                self.changed()
        future.add_done_callback(done)

    def _accepted(self, attempt, handle):
        if not handle.accepted:
            self.manager.on_goal_response(attempt.attempt_id, False)
            return
        self._handles[attempt.attempt_id] = handle
        self.audit("nav2_goal_accepted", attempt, {
            "goal_uuid": [int(value) for value in handle.goal_id.uuid],
        })
        if self._stopping:
            # Clock faults may prevent the core accepting further callbacks.
            # Cancel the physical goal while retaining the core reservation.
            handle.cancel_goal_async()
            return
        self.manager.on_goal_response(attempt.attempt_id, True)
        self._watch(handle.get_result_async(), attempt, "result", self._result)

    def _cancelled(self, attempt, response):
        handle = self._handles[attempt.attempt_id]
        accepted = response.return_code == 0 and any(
            list(goal.goal_id.uuid) == list(handle.goal_id.uuid)
            for goal in response.goals_canceling)
        self.manager.on_cancel_response(attempt.attempt_id, accepted)

    def _result(self, attempt, response):
        code = response.result.error_code
        message = response.result.error_msg
        self.audit("nav2_result", attempt, {
            "status": response.status, "error_code": code, "error_msg": message,
        })
        if response.status == 4:  # action_msgs/GoalStatus.STATUS_SUCCEEDED
            outcome = NavigationOutcome.SUCCEEDED if code == 0 else NavigationOutcome.FAILED
        elif response.status == 5:  # STATUS_CANCELED
            outcome = NavigationOutcome.CANCELLED
        elif response.status == 6:  # STATUS_ABORTED
            outcome = NavigationOutcome.FAILED
        else:
            self._error(attempt, "result", "unrecognized/nonterminal action result")
            return
        failure = (self.classify_failure(response.status, code, message)
                   if outcome == NavigationOutcome.FAILED else FailureReason.UNKNOWN)
        self.manager.on_result(attempt.attempt_id, outcome, message, failure=failure)
        self._handles.pop(attempt.attempt_id, None)

    def _feedback(self, attempt, message):
        if not self._current(attempt):
            return
        feedback = message.feedback
        data = {}
        for key in ("distance_remaining", "number_of_recoveries"):
            if hasattr(feedback, key):
                data[key] = getattr(feedback, key)
        for key in ("navigation_time", "estimated_time_remaining"):
            if hasattr(feedback, key):
                duration = getattr(feedback, key)
                data[key] = duration.sec + duration.nanosec / 1e9
        if hasattr(feedback, "current_pose"):
            pose = feedback.current_pose
            data["current_pose"] = {
                "frame_id": pose.header.frame_id,
                "x": pose.pose.position.x, "y": pose.pose.position.y,
            }
        try:
            self.manager.on_feedback(attempt.attempt_id, data)
        except Exception as exc:
            self.fault(str(exc))
        self.changed()

    def _error(self, attempt, operation, message):
        try:
            self.manager.on_transport_error(attempt.attempt_id, operation, message)
        except ValueError as exc:
            self.fault(str(exc))

    def check_timeouts(self):
        for key, (deadline, attempt) in list(self._waiting.items()):
            if self.steady_clock() >= deadline:
                self._waiting.pop(key, None)
                if self._current(attempt):
                    self._error(attempt, key[1], "action transport/result timeout; reservation retained")
        self.changed()

    def cancel_for_shutdown(self):
        """Best-effort physical cancellation only; never asserts quiescence."""
        self._stopping = True
        for handle in tuple(self._handles.values()):
            try:
                handle.cancel_goal_async()
            except Exception:
                pass
