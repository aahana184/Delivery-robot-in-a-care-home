import importlib.util
import json
import subprocess
import sys
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import Mock, patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ros2_ws/src/carehome_task_manager"))

from carehome_task_manager.nav2_bridge import classify_delivery_failure  # noqa: E402
from experiments import ros_pair  # noqa: E402
from experiments.ros_pair import TrolleyWatch, read_run_start, trolley_present, verify_pair  # noqa: E402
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


def fake_check(*answers):
    """A gz check that gives these answers in turn; an exception in the list is raised."""
    remaining = list(answers)
    calls = []

    def check():
        calls.append(len(calls) + 1)
        answer = remaining.pop(0)
        if isinstance(answer, BaseException):
            raise answer
        return answer

    return check, calls


def gz_list(*models, returncode=0, stderr=""):
    output = "".join(f"- {model}\n" for model in models)
    return subprocess.CompletedProcess(["gz", "model", "--list"], returncode, output, stderr)


class TrolleyWatchTests(unittest.TestCase):
    def test_trolley_present_reads_the_gz_model_list(self):
        with patch.object(ros_pair.subprocess, "run", return_value=gz_list("carehome_robot", "doorway_trolley")):
            self.assertTrue(trolley_present())
        with patch.object(ros_pair.subprocess, "run", return_value=gz_list("carehome_robot", "ground_plane")):
            self.assertFalse(trolley_present())
        for result in (gz_list("doorway_trolley"), gz_list(returncode=1, stderr="no world")):
            with patch.object(ros_pair.subprocess, "run", return_value=result):
                with self.assertRaisesRegex(RuntimeError, "Could not verify"):
                    trolley_present()

    def test_a_slow_gz_call_is_unknown_instead_of_ending_the_leg(self):
        slow = subprocess.TimeoutExpired(["gz", "model", "--list"], 10)
        with patch.object(ros_pair.subprocess, "run", side_effect=[slow, gz_list("carehome_robot")]):
            watch = TrolleyWatch()
            self.assertIsNone(watch.present())
            self.assertFalse(watch.present())
        self.assertEqual((watch.failed_checks, watch.failures_in_a_row), (1, 0))
        self.assertIn("TimeoutExpired", watch.last_error)

    def test_a_failed_poll_is_retried_at_the_next_poll(self):
        check, calls = fake_check(subprocess.TimeoutExpired("gz", 10), True, RuntimeError("no robot"), False)
        watch = TrolleyWatch(check)
        watch.next_check_at = 180
        clock = [179.0]

        def poll_at(t):
            clock[0] = t
            return watch.poll(lambda: clock[0])

        self.assertIsNone(poll_at(179.0))  # not due yet: gz is not called
        self.assertEqual(calls, [])
        self.assertIsNone(poll_at(180.0))  # slow call: unknown, look again in 2 s
        self.assertEqual(watch.next_check_at, 182.0)
        self.assertIsNone(poll_at(181.0))
        self.assertEqual(len(calls), 1)
        self.assertIsNone(poll_at(182.0))  # still there
        self.assertIsNone(poll_at(184.0))  # failed call: unknown again
        self.assertEqual(poll_at(186.0), 186.0)  # gone: the time is returned once
        self.assertIsNone(poll_at(300.0))
        self.assertEqual(len(calls), 4)
        self.assertEqual(watch.failed_checks, 2)
        self.assertIn("no robot", watch.last_error)

    def test_only_five_failed_calls_in_a_row_end_the_leg(self):
        errors = [OSError("gz not found"), subprocess.TimeoutExpired("gz", 10), RuntimeError("odd list")]
        check, _ = fake_check(*errors, OSError("again"), True, *errors, OSError("again"), OSError("fifth"))
        watch = TrolleyWatch(check)
        for _ in range(4):
            self.assertIsNone(watch.present())
        self.assertTrue(watch.present())  # an answer starts the count again
        for _ in range(4):
            self.assertIsNone(watch.present())
        with self.assertRaisesRegex(RuntimeError, "failed 5 times in a row.*fifth"):
            watch.present()
        self.assertEqual(watch.failed_checks, 9)

    def test_wait_for_answer_pauses_between_failed_calls(self):
        check, calls = fake_check(RuntimeError("busy"), subprocess.TimeoutExpired("gz", 10), True)
        pause = Mock()
        self.assertTrue(TrolleyWatch(check).wait_for_answer(pause))
        self.assertEqual((len(calls), pause.call_count), (3, 2))
        check, _ = fake_check(*[RuntimeError("down")] * 5)
        pause = Mock()
        with self.assertRaisesRegex(RuntimeError, "5 times in a row"):
            TrolleyWatch(check).wait_for_answer(pause)
        self.assertEqual(pause.call_count, 4)
