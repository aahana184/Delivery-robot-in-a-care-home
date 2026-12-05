import importlib.util
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

from experiments.ros_pair import read_run_start, verify_pair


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

    def test_pair_compares_effective_settings_and_readiness_relative_window(self):
        with TemporaryDirectory() as directory:
            root = Path(directory)
            for mode, ready in (("fixed_order", 10), ("adaptive", 12)):
                path = root / mode / "run-1" / "manifest.json"
                path.parent.mkdir(parents=True)
                leg = dict(pair_id="pair", scenario="s1", world="care_home", requests=[], seed=1,
                           detector={}, tool_versions={}, git_revision="abc", git_dirty=False, rendering="egl",
                           robot="carehome_delivery_robot", doorway_look_first=False, trolley_clear_after_s=None,
                           policy=dict(mode=mode, enforce_adaptive_attempt_timeout=True, max_attempts=3),
                           started_at=0, ready_at=ready, limit_seconds=ready + 900)
                path.write_text(json.dumps(leg))
            verify_pair(root)
            for field, wrong in (("limit_seconds", 900), ("requests", ["late"]),
                                 ("policy", dict(leg["policy"], max_attempts=4))):
                with self.subTest(field=field):
                    path.write_text(json.dumps(dict(leg, **{field: wrong})))
                    with self.assertRaisesRegex(RuntimeError, "different"):
                        verify_pair(root)

    @unittest.skipUnless(importlib.util.find_spec("carehome_interfaces") and
                         importlib.util.find_spec("nav2_msgs"), "requires built Jazzy overlay")
    def test_real_s6_controller_patience_abort_is_retryable(self):
        from carehome_task_manager.nav2_bridge import classify_delivery_failure
        from task_manager.policy import FailureReason

        self.assertEqual(classify_delivery_failure(6, 104, "", mode="fixed_order"), FailureReason.NAVIGATION_TIMEOUT)
        self.assertEqual(classify_delivery_failure(6, 104, "controller timeout"), FailureReason.UNKNOWN)
        self.assertEqual(classify_delivery_failure(6, 208, ""), FailureReason.NO_PATH)
        self.assertEqual(classify_delivery_failure(5, 208, ""), FailureReason.UNKNOWN)
        self.assertEqual(classify_delivery_failure(4, 104, ""), FailureReason.UNKNOWN)
        self.assertEqual(classify_delivery_failure(6, 101, "patience exceeded"), FailureReason.UNKNOWN)
