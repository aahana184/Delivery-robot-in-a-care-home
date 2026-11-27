"""Persist each task-manager event as one JSON line."""

import json
import os
from pathlib import Path
from tempfile import mkdtemp


class ExperimentLogger:
    def __init__(self):
        root = Path(os.environ.get("CAREHOME_LOG_DIR", "experiments/outputs"))
        root.mkdir(parents=True, exist_ok=True)
        run_directory = Path(mkdtemp(prefix="run-", dir=root)).resolve()
        self.path = run_directory / "events.jsonl"

    def write_event(self, event):
        line = json.dumps(event, ensure_ascii=False)
        with self.path.open("a", encoding="utf-8") as stream:
            stream.write(line + "\n")
