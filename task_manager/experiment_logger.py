"""Persist core and ROS events in a single run directory."""

import json
import logging
from pathlib import Path
from tempfile import mkdtemp


class ExperimentLogger:
    def __init__(self, root, warn=logging.getLogger(__name__).warning):
        root = Path(root)
        if not root.is_absolute():
            raise ValueError("experiment log directory must be absolute")
        root.mkdir(parents=True, exist_ok=True)
        self.path = Path(mkdtemp(prefix="run-", dir=root)) / "events.jsonl"
        self._seen = set()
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

    def write_event(self, event):
        key = (event["run_id"], event["source"], event["sequence"])
        if self.error is not None or key in self._seen:
            return
        try:
            with self.path.open("a", encoding="utf-8") as stream:
                stream.write(json.dumps(event, ensure_ascii=False) + "\n")
        except OSError as exc:
            self.error = exc
            self._warn(f"Experiment logging disabled: {exc}")
            return
        self._seen.add(key)
