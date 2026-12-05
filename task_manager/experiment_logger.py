"""Persist core and ROS events in a single run directory."""

import json
import logging
from pathlib import Path
from tempfile import mkdtemp

from .models import nonnegative_number


class ExperimentLogger:
    """Append events to <root>/run-*/events.jsonl, once per (run, source, sequence).

    Nav2 sends navigation feedback many times a second, and saving every one made
    long runs' logs very large. The file keeps at most one navigation_feedback
    event per attempt in each feedback_period_s seconds of run time (0 keeps them
    all), so the sequence numbers of saved feedback events have gaps. Every other
    event is saved. Only the file is thinned: the core's in-memory events and the
    events the ROS node publishes are unchanged. experiments/metrics.py does not
    read navigation_feedback.
    """

    def __init__(self, root, warn=logging.getLogger(__name__).warning, feedback_period_s=1.0):
        if not nonnegative_number(feedback_period_s):
            raise ValueError("feedback_period_s must be a finite number of seconds, 0 or more")
        root = Path(root)
        if not root.is_absolute():
            raise ValueError("experiment log directory must be absolute")
        root.mkdir(parents=True, exist_ok=True)
        self.path = Path(mkdtemp(prefix="run-", dir=root)) / "events.jsonl"
        self.feedback_period_s = feedback_period_s
        self._seen = set()
        self._feedback_saved_at = {}  # (run_id, source, attempt_id) -> time of the last saved feedback
        self._warn = warn
        self.error = None

    @classmethod
    def optional(cls, root, warn):
        if root:
            try:
                return cls(root, warn)
            except (OSError, ValueError) as exc:
                warn(f"Experiment logging disabled: {exc}")
        return None

    @staticmethod
    def _feedback_key(event):
        """The attempt a navigation_feedback event belongs to, or None for other events."""
        if event.get("event_type") != "navigation_feedback":
            return None
        return event["run_id"], event["source"], event.get("attempt_id")

    def _skip_feedback(self, event):
        """True for navigation feedback that comes too soon after the last saved one."""
        key = self._feedback_key(event)
        if key is None or not self.feedback_period_s:
            return False
        last = self._feedback_saved_at.get(key)
        return last is not None and event["timestamp"] - last < self.feedback_period_s

    def write_event(self, event):
        key = (event["run_id"], event["source"], event["sequence"])
        if self.error is not None or key in self._seen or self._skip_feedback(event):
            return
        try:
            with self.path.open("a", encoding="utf-8") as stream:
                stream.write(json.dumps(event, ensure_ascii=False) + "\n")
        except OSError as exc:
            self.error = exc
            self._warn(f"Experiment logging disabled: {exc}")
            return
        self._seen.add(key)
        feedback = self._feedback_key(event)
        if feedback is not None:
            self._feedback_saved_at[feedback] = event["timestamp"]
