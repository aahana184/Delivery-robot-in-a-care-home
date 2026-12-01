import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from experiments.ros_pair import read_run_start


class RosPairTests(unittest.TestCase):
    def test_reads_core_start_after_adapter_event_and_checks_run_and_policy(self):
        with TemporaryDirectory() as directory:
            path = Path(directory) / "events.jsonl"
            start = dict(run_id="pair-run", source="task_manager", event_type="run_started",
                         details={"policy_config": {"mode": "fixed_order"}}, timestamp=0)
            events = [dict(start, source="task_manager_ros", event_type="adapter_configured", details={}),
                      dict(start, run_id="other"), start]
            path.write_text("".join(json.dumps(e) + "\n" for e in events))
            self.assertEqual(read_run_start(path, "pair-run", "fixed_order"), start)
            with self.assertRaisesRegex(RuntimeError, "scheduling policy"):
                read_run_start(path, "pair-run", "adaptive")
            with self.assertRaisesRegex(RuntimeError, "Missing run_started"):
                read_run_start(path, "missing", "fixed_order")
