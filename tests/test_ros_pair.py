import importlib.util
import json
import sys
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ros2_ws/src/carehome_task_manager"))

from carehome_task_manager.nav2_bridge import classify_delivery_failure  # noqa: E402
from experiments.ros_pair import read_run_start, verify_pair  # noqa: E402
from task_manager.policy import FailureReason  # noqa: E402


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


class Nav2FailureMappingTests(unittest.TestCase):
    """classify_delivery_failure is plain Python, so these checks run without ROS."""

    ABORTED, PATIENCE_EXCEEDED, NO_VALID_PATH = 6, 104, 208
    MODES = ("fixed_order", "adaptive", "baseline")

    def test_no_valid_path_abort_is_a_retryable_no_path_in_every_mode(self):
        for mode in self.MODES:
            for patience in (False, True):
                with self.subTest(mode=mode, retry_patience_exceeded=patience):
                    self.assertEqual(classify_delivery_failure(
                        self.ABORTED, self.NO_VALID_PATH, "", mode=mode, retry_patience_exceeded=patience),
                        FailureReason.NO_PATH)

    def test_controller_patience_abort_is_retryable_for_fixed_order_and_paired_runs(self):
        def classify(**options):
            return classify_delivery_failure(self.ABORTED, self.PATIENCE_EXCEEDED, "", **options)

        self.assertEqual(classify(mode="fixed_order"), FailureReason.NAVIGATION_TIMEOUT)
        # Paired runs set retry_patience_exceeded, so adaptive retries the same abort as fixed_order.
        self.assertEqual(classify(mode="adaptive", retry_patience_exceeded=True), FailureReason.NAVIGATION_TIMEOUT)
        self.assertEqual(classify(mode="baseline", retry_patience_exceeded=True), FailureReason.NAVIGATION_TIMEOUT)
        # Outside paired runs adaptive keeps an unclassified controller abort.
        self.assertEqual(classify(mode="adaptive"), FailureReason.UNKNOWN)
        self.assertEqual(classify_delivery_failure(6, 104, "controller timeout"), FailureReason.UNKNOWN)
        self.assertTrue(FailureReason.NAVIGATION_TIMEOUT.retryable)
        self.assertFalse(FailureReason.UNKNOWN.retryable)

    def test_other_statuses_codes_and_messages_are_unknown(self):
        for status, code in ((5, 208), (4, 104), (4, 208), (6, 0), (6, 101), (6, 105), (6, 207)):
            for mode in self.MODES:
                for patience in (False, True):
                    with self.subTest(status=status, code=code, mode=mode, retry_patience_exceeded=patience):
                        self.assertEqual(classify_delivery_failure(
                            status, code, "patience exceeded", mode=mode, retry_patience_exceeded=patience),
                            FailureReason.UNKNOWN)

    @unittest.skipUnless(importlib.util.find_spec("action_msgs") and importlib.util.find_spec("nav2_msgs"),
                         "requires the ROS 2 Jazzy action_msgs and nav2_msgs packages")
    def test_mapping_uses_the_installed_nav2_codes(self):
        from action_msgs.msg import GoalStatus
        from nav2_msgs.action import ComputePathToPose, FollowPath

        self.assertEqual(GoalStatus.STATUS_ABORTED, self.ABORTED)
        self.assertEqual(FollowPath.Result.PATIENCE_EXCEEDED, self.PATIENCE_EXCEEDED)
        self.assertEqual(ComputePathToPose.Result.NO_VALID_PATH, self.NO_VALID_PATH)
