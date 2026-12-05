import contextlib
import importlib.util
import io
import json
import subprocess
import sys
import types
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import Mock, patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "ros2_ws/src/carehome_task_manager"))

from carehome_task_manager.nav2_bridge import classify_delivery_failure  # noqa: E402
from experiments import ros_pair  # noqa: E402
from experiments.ros_pair import (  # noqa: E402
    TrolleyWatch, parse_args, read_run_start, run_batch, seed_range, trolley_present, verify_pair,
)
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


def quiet_parse(argv):
    """parse_args without argparse's usage message on stderr."""
    with contextlib.redirect_stderr(io.StringIO()):
        return parse_args(argv)[1]


class BatchArgumentTests(unittest.TestCase):
    def test_seed_items_are_single_seeds_or_ranges(self):
        self.assertEqual(seed_range("3"), [3])
        self.assertEqual(seed_range("1-5"), [1, 2, 3, 4, 5])
        self.assertEqual(seed_range("7-7"), [7])
        for text in ("5-1", "x", "-1", "1-", "1--3", "1.5", ""):
            with self.subTest(text=text):
                with self.assertRaises(Exception) as caught:
                    seed_range(text)
                self.assertEqual(type(caught.exception).__name__, "ArgumentTypeError")

    def test_old_single_pair_command_still_means_one_pair(self):
        self.assertEqual(quiet_parse([]).pairs, [(1, "s1")])
        self.assertEqual(quiet_parse(["--scenario", "s3", "--seed", "4"]).pairs, [(4, "s3")])
        args = quiet_parse(["--scenario", "s3", "--no-doorway-look-first"])
        self.assertEqual((args.pairs, args.doorway_look_first), ([(1, "s3")], False))
        self.assertTrue(quiet_parse(["--single"]).single)

    def test_batch_runs_every_scenario_for_each_seed_in_a_fixed_order(self):
        args = quiet_parse(["--scenario", "s1", "s2", "s3", "--seeds", "1-2", "5"])
        self.assertEqual(args.pairs, [(1, "s1"), (1, "s2"), (1, "s3"), (2, "s1"), (2, "s2"), (2, "s3"),
                                      (5, "s1"), (5, "s2"), (5, "s3")])
        self.assertEqual(quiet_parse(["--seeds", "3", "1", "2"]).pairs, [(3, "s1"), (1, "s1"), (2, "s1")])
        self.assertEqual(quiet_parse(["--scenario", "s4", "s2", "--seed", "9"]).pairs, [(9, "s4"), (9, "s2")])

    def test_bad_batch_options_are_refused(self):
        for argv in (["--seed", "1", "--seeds", "2"], ["--seeds", "3-1"], ["--seeds", "a"],
                     ["--seeds", "1-3", "2"], ["--scenario", "s1", "s1"], ["--scenario", "s9"],
                     ["--scenario", "s3_120"], ["--seeds"]):
            with self.subTest(argv=argv):
                with self.assertRaises(SystemExit) as caught:
                    quiet_parse(argv)
                self.assertEqual(caught.exception.code, 2)


class FakeGazebo:
    """Patch out Gazebo for main(): legs are recorded calls, outputs go to a temporary folder."""

    def __init__(self, fail=lambda env: False, metrics=None):
        self.fail = fail
        self.metrics = metrics  # called with the pair folder when metrics "runs"
        self.calls = []
        # The runner refuses a checkout with uncommitted changes; tests must not
        # depend on the state of the checkout they run in.
        self.git = {"git_revision": "abc", "git_dirty": False}

    def run(self, command, **options):
        self.calls.append((command, options))
        env = options.get("env") or {}
        if command[0] == "bash" and self.fail(env):
            raise subprocess.CalledProcessError(1, command)
        if "experiments.metrics" in command and self.metrics:
            self.metrics(Path(command[command.index("--output") + 1]))
        return subprocess.CompletedProcess(command, 0)

    def legs(self):
        return [options["env"] for command, options in self.calls if command[0] == "bash"]

    @contextlib.contextmanager
    def patched(self):
        robots = types.ModuleType("carehome_simulation.robots")
        robots.default_robot = lambda: "carehome_delivery_robot"
        robots.robot_names = lambda: ["carehome_delivery_robot", "turtlebot3_burger"]
        modules = {"carehome_simulation": types.ModuleType("carehome_simulation"),
                   "carehome_simulation.robots": robots}
        with TemporaryDirectory() as directory, \
                patch.dict(sys.modules, modules), \
                patch.dict(ros_pair.os.environ, {"ROBOT": ""}), \
                patch.object(ros_pair, "OUTPUTS", Path(directory)), \
                patch.object(ros_pair, "git_provenance", return_value=self.git), \
                patch.object(ros_pair, "verify_pair") as verify, \
                patch.object(ros_pair.subprocess, "run", side_effect=self.run), \
                contextlib.redirect_stdout(io.StringIO()) as stdout:
            self.outputs, self.verify, self.stdout = Path(directory), verify, stdout
            yield self


class RunnerTests(unittest.TestCase):
    def test_single_pair_runs_both_legs_then_metrics_and_writes_no_batch_file(self):
        gazebo = FakeGazebo()
        with gazebo.patched():
            self.assertIsNone(ros_pair.main(["--scenario", "s3", "--seed", "4"]))
            pairs = list(gazebo.outputs.glob("pair-*"))
            self.assertEqual(len(pairs), 1)
            self.assertEqual(list(gazebo.outputs.glob("batch-*")), [])
            root = pairs[0]
            self.assertEqual(sorted(p.name for p in root.iterdir()), ["adaptive", "fixed_order"])
            self.assertIn(f"Gazebo pair: {root}", gazebo.stdout.getvalue())
        commands = [command for command, _ in gazebo.calls]
        self.assertEqual(commands, [["bash", "simulation/verify_navigation.sh"]] * 2 +
                         [[sys.executable, "-m", "experiments.metrics", "--input", str(root), "--output", str(root)]])
        self.assertEqual([env["PAIR_MODE"] for env in gazebo.legs()], ["fixed_order", "adaptive"])
        for env in gazebo.legs():
            self.assertEqual((env["PAIR_SCENARIO"], env["CAREHOME_GZ_SEED"], env["PAIR_LOOK_FIRST"],
                              env["WORLD"], env["PAIR_ID"]),
                             ("s3", "4", "true", "care_home_blocked", root.name[len("pair-"):]))
            self.assertIn("doorway_look_first:=true enforce_adaptive_attempt_timeout:=true", env["LAUNCH_ARGS"])
        gazebo.verify.assert_called_once_with(root)

    def test_single_pair_failure_still_stops_with_the_error(self):
        gazebo = FakeGazebo(fail=lambda env: env["PAIR_MODE"] == "fixed_order")
        with gazebo.patched():
            with self.assertRaises(subprocess.CalledProcessError):
                ros_pair.main(["--scenario", "s1"])
            self.assertEqual(list(gazebo.outputs.glob("batch-*")), [])
        self.assertEqual(len(gazebo.calls), 1)

    def test_batch_keeps_going_after_a_failed_pair_and_saves_a_record(self):
        def fail(env):
            return (env["PAIR_SCENARIO"], env["CAREHOME_GZ_SEED"], env["PAIR_MODE"]) == ("s3", "1", "adaptive")

        gazebo = FakeGazebo(fail)
        with gazebo.patched():
            with self.assertRaises(SystemExit) as caught:
                ros_pair.main(["--scenario", "s1", "s3", "--seeds", "1-2"])
            self.assertEqual(caught.exception.code, 1)
            batches = list(gazebo.outputs.glob("batch-*.jsonl"))
            self.assertEqual(len(batches), 1)
            records = [json.loads(line) for line in batches[0].read_text().splitlines()]
            for record in records:
                self.assertTrue((gazebo.outputs / record["pair_folder"]).is_dir())
            printed = gazebo.stdout.getvalue()
        self.assertEqual([(r["seed"], r["scenario"], r["status"]) for r in records],
                         [(1, "s1", "ok"), (1, "s3", "failed"), (2, "s1", "ok"), (2, "s3", "ok")])
        failed = records[1]
        self.assertEqual(failed["failed_stage"], "adaptive")
        self.assertIn("CalledProcessError", failed["error"])
        self.assertEqual([(r["failed_stage"], r["error"]) for r in records if r is not failed], [(None, None)] * 3)
        self.assertEqual([r["doorway_look_first"] for r in records], [False, True, False, True])
        self.assertEqual([r["index"] for r in records], [1, 2, 3, 4])
        self.assertEqual({(r["total"], r["robot"], r["batch_id"]) for r in records},
                         {(4, "carehome_delivery_robot", batches[0].stem[len("batch-"):])})
        # Three runs (two legs and metrics) for each pair, except the failed one, which stopped at its second leg.
        self.assertEqual(len(gazebo.calls), 3 + 2 + 3 + 3)
        self.assertEqual([(env["CAREHOME_GZ_SEED"], env["PAIR_SCENARIO"], env["PAIR_MODE"]) for env in gazebo.legs()],
                         [(seed, scenario, mode) for seed in "12" for scenario in ("s1", "s3")
                          for mode in ("fixed_order", "adaptive")])
        self.assertIn("3 of 4 pairs ok", printed)
        self.assertIn("failed in adaptive", printed)

    def test_a_pair_whose_run_metrics_left_out_is_not_ok(self):
        # Metrics exits 0 when it leaves a run out, so the runner reads excluded_runs.csv.
        def metrics(root):
            rows = ["folder,pair_id,scenario,policy,reason"]
            if len(list(gazebo.outputs.glob("pair-*"))) == 2:  # the second pair, s3
                rows.append("run-x,p,s3,adaptive,Persisted request states do not match the run manifest")
            (root / "excluded_runs.csv").write_text("﻿" + "\n".join(rows) + "\n", encoding="utf-8")

        gazebo = FakeGazebo(metrics=metrics)
        with gazebo.patched():
            with self.assertRaises(SystemExit):
                ros_pair.main(["--scenario", "s1", "s3", "--seeds", "1"])
            records = [json.loads(line) for line in
                       next(gazebo.outputs.glob("batch-*.jsonl")).read_text().splitlines()]
        self.assertEqual([(r["scenario"], r["status"], r["failed_stage"]) for r in records],
                         [("s1", "ok", None), ("s3", "failed", "metrics")])
        self.assertIn("metrics left out adaptive run: Persisted request states do not match the run manifest",
                      records[1]["error"])

    def test_ctrl_c_saves_the_current_pair_and_stops_the_batch(self):
        started = []

        def run(scenario, data, seed, robot, doorway_look_first, *, pair_id, on_stage, launch_args):
            started.append((seed, scenario))
            on_stage("fixed_order")
            if scenario == "s2":
                raise KeyboardInterrupt
            on_stage("adaptive")

        with TemporaryDirectory() as directory, patch.object(ros_pair, "OUTPUTS", Path(directory)), \
                contextlib.redirect_stdout(io.StringIO()):
            with self.assertRaises(KeyboardInterrupt):
                run_batch([(1, "s1"), (1, "s2"), (1, "s3")], {"s1": {}, "s2": {}, "s3": {}}, "robot", run=run)
            path, = Path(directory).glob("batch-*.jsonl")
            records = [json.loads(line) for line in path.read_text().splitlines()]
        self.assertEqual(started, [(1, "s1"), (1, "s2")])
        self.assertEqual([(r["scenario"], r["status"], r["failed_stage"]) for r in records],
                         [("s1", "ok", None), ("s2", "interrupted", "fixed_order")])


class ScenarioListTests(unittest.TestCase):
    def test_new_scenarios_are_accepted(self):
        self.assertEqual(ros_pair.SCENARIOS, ("s1", "s2", "s3", "s3_60", "s3_300", "s4", "s5", "s6", "s7"))
        args = quiet_parse(["--scenario", "s3_60", "s3", "s3_300", "s7", "--seed", "2"])
        self.assertEqual(args.pairs, [(2, "s3_60"), (2, "s3"), (2, "s3_300"), (2, "s7")])

    def test_doorway_look_first_defaults_on_for_every_trolley_scenario(self):
        for name in ros_pair.SCENARIOS:
            data, _ = ros_pair.load(name)
            with self.subTest(scenario=name):
                self.assertEqual(ros_pair.look_first_for(data, None), name in ("s3", "s3_60", "s3_300"))
                self.assertFalse(ros_pair.look_first_for(data, False))
                self.assertTrue(ros_pair.look_first_for(data, True))
        self.assertFalse(ros_pair.look_first_for({}, None))
        self.assertFalse(ros_pair.look_first_for({"trolley_clear_after_s": None}, None))

    def test_s3_variants_run_like_s3_and_s7_like_s4(self):
        gazebo = FakeGazebo()
        with gazebo.patched():
            self.assertIsNone(ros_pair.main(["--scenario", "s3_60", "s3_300", "s7", "--seed", "1"]))
            records = [json.loads(line) for line in
                       next(gazebo.outputs.glob("batch-*.jsonl")).read_text().splitlines()]
        self.assertEqual([(r["scenario"], r["status"], r["doorway_look_first"]) for r in records],
                         [("s3_60", "ok", True), ("s3_300", "ok", True), ("s7", "ok", False)])
        self.assertEqual([(env["PAIR_SCENARIO"], env["PAIR_LOOK_FIRST"], env["WORLD"]) for env in gazebo.legs()[::2]],
                         [("s3_60", "true", "care_home_blocked"), ("s3_300", "true", "care_home_blocked"),
                          ("s7", "false", "care_home_blocked")])


class ArrivalTests(unittest.TestCase):
    """The ground-truth arrival record is plain Python, so fake poses are enough."""

    SPAWN = (-3.1, -4.0, 0.0)  # documented start pose; the SLAM map origin
    GOALS = {"room_1": {"x": 5.6, "y": 0.0, "yaw": 0.0}, "room_2": {"x": 5.6, "y": 4.0, "yaw": 0.0}}
    BOUNDS = {"evaluation_only_world_bounds": {
        "room_1": {"x_min": 1.35, "x_max": 4.95, "y_min": -6.0, "y_max": -2.075}}}

    @staticmethod
    def inside_room():
        sys.path.insert(0, str(ROOT / "ros2_ws/src/carehome_navigation"))
        from carehome_navigation.room_goal import inside_room
        return inside_room

    def arrivals(self, origin=SPAWN):
        inside_room = self.inside_room()
        return ros_pair.Arrivals(self.GOALS, lambda room, x, y: inside_room(self.BOUNDS, room, x, y), origin)

    def test_map_origin_comes_from_one_pose_seen_in_both_frames(self):
        origin = ros_pair.map_origin_in_world((-3.1, -4.0, 0.0), (0.0, 0.0, 0.0))
        self.assertEqual(origin, (-3.1, -4.0, 0.0))
        # The robot has already moved 1 m forward in the map: the origin stays where it started.
        x, y, yaw = ros_pair.map_origin_in_world((-2.1, -4.0, 0.0), (1.0, 0.0, 0.0))
        self.assertEqual((round(x, 9), round(y, 9), yaw), (-3.1, -4.0, 0.0))
        # A map frame turned a quarter turn against the world.
        quarter = ros_pair.math.pi / 2
        x, y, yaw = ros_pair.map_origin_in_world((2.0, 3.0, quarter), (1.0, 0.0, 0.0))
        self.assertEqual((round(x, 9), round(y, 9), yaw), (2.0, 2.0, quarter))

    def test_records_pose_goal_error_and_room_at_the_first_delivery(self):
        arrivals = self.arrivals()
        arrivals.delivered("r1", "room_1", 123.5, (2.8, -4.3))
        self.assertEqual(arrivals.records, {"r1": dict(room="room_1", at=123.5, x=2.8, y=-4.3, goal_x=2.5,
                                                       goal_y=-4.0, error_m=0.424, inside_room=True)})
        arrivals.delivered("r1", "room_1", 200.0, (0.0, 0.0))  # a repeated status changes nothing
        self.assertEqual(arrivals.records["r1"]["at"], 123.5)
        self.assertIsNone(arrivals.error)
        json.dumps(arrivals.records)  # plain JSON values for the manifest

    def test_a_delivery_reported_outside_the_room_is_recorded_as_such(self):
        arrivals = self.arrivals()
        arrivals.delivered("r1", "room_1", 50.0, (0.9, -4.0))  # still in the corridor
        self.assertEqual((arrivals.records["r1"]["inside_room"], arrivals.records["r1"]["error_m"]), (False, 1.6))

    def test_goal_follows_a_turned_map_frame(self):
        quarter = ros_pair.math.pi / 2
        arrivals = self.arrivals(origin=(1.0, 1.0, quarter))
        arrivals.delivered("r2", "room_2", 10.0, (-3.0, 6.6))
        record = arrivals.records["r2"]
        self.assertEqual((record["goal_x"], record["goal_y"], record["error_m"]), (-3.0, 6.6, 0.0))

    def test_room_without_bounds_is_not_judged(self):
        arrivals = self.arrivals()
        arrivals.delivered("r2", "room_2", 10.0, (2.5, 0.0))
        self.assertIsNone(arrivals.records["r2"]["inside_room"])
        self.assertEqual(arrivals.records["r2"]["error_m"], 0.0)

    def test_no_pose_or_no_map_origin_leaves_the_request_out(self):
        arrivals = self.arrivals()
        arrivals.delivered("r1", "room_1", 10.0, None)
        self.assertEqual((arrivals.records, arrivals.error), ({}, None))
        arrivals.delivered("r1", "room_1", 12.0, (2.5, -4.0))  # a later status with a pose still counts
        self.assertEqual(arrivals.records["r1"]["at"], 12.0)
        late = self.arrivals(origin=None)
        late.delivered("r1", "room_1", 10.0, (2.5, -4.0))
        self.assertEqual((late.records, late.error), ({}, None))

    def test_a_problem_is_kept_as_text_and_never_raised(self):
        for room, pose, problem in (("room_9", (2.5, -4.0), "r1: KeyError"),  # no goal for this room
                                    ("room_1", (float("nan"), -4.0), "r1: ValueError"),
                                    ("room_1", ("east", -4.0), "r1: ValueError"),
                                    ("room_1", (2.5,), "r1: IndexError")):
            with self.subTest(room=room, pose=pose):
                arrivals = self.arrivals()
                arrivals.delivered("r1", room, 10.0, pose)
                self.assertEqual(arrivals.records, {})
                self.assertIn(problem, arrivals.error)
        first_error = arrivals.error

        def broken(room, x, y):
            raise RuntimeError("no bounds file")

        failing = ros_pair.Arrivals(self.GOALS, broken, self.SPAWN)
        failing.delivered("r1", "room_1", 10.0, (2.5, -4.0))
        self.assertEqual((failing.records, failing.error), ({}, "r1: RuntimeError: no bounds file"))
        arrivals.delivered("r2", "room_2", 11.0, (2.5, 0.0))  # later requests are still recorded
        self.assertIn("r2", arrivals.records)
        arrivals.delivered("r3", "room_9", 12.0, (2.5, 0.0))  # the first problem is the one kept
        self.assertEqual(arrivals.error, first_error)

    def test_fixture_files_give_goals_inside_their_rooms(self):
        config = ROOT / "ros2_ws/src/carehome_navigation/config"
        goals = json.loads((config / "carehome_destinations.json").read_text())["destinations"]
        bounds = json.loads((config / "room_goals.json").read_text())
        inside_room = self.inside_room()
        arrivals = ros_pair.Arrivals(goals, lambda room, x, y: inside_room(bounds, room, x, y), self.SPAWN)
        for index, room in enumerate(sorted(goals)):
            goal = goals[room]
            arrivals.delivered(f"r{index}", room, 1.0, (goal["x"] + self.SPAWN[0], goal["y"] + self.SPAWN[1]))
        self.assertEqual(len(arrivals.records), 3)
        for record in arrivals.records.values():
            self.assertEqual((record["error_m"], record["inside_room"]), (0.0, True))


class LaunchArgumentTests(unittest.TestCase):
    def test_launch_arg_items_are_name_and_value(self):
        self.assertEqual(ros_pair.launch_arg("slam_params:=/tmp/slam-2.yaml"), ("slam_params", "/tmp/slam-2.yaml"))
        self.assertEqual(ros_pair.launch_arg("gain:=-0.5"), ("gain", "-0.5"))
        for text in ("gain", "gain=1", "gain:=", ":=1", "1gain:=2", "gain:=a b", "gain:=$(reboot)",
                     "gain:=1;ls", "gain:=*", "a b:=1", "gain :=1", "gain:=1\n", "robot:=turtlebot3_burger",
                     "policy_mode:=adaptive", "world:=care_home", "doorway_look_first:=true"):
            with self.subTest(text=text):
                with self.assertRaises(Exception) as caught:
                    ros_pair.launch_arg(text)
                self.assertEqual(type(caught.exception).__name__, "ArgumentTypeError")

    def test_parse_collects_repeated_launch_args_in_order(self):
        self.assertEqual(quiet_parse([]).launch_args, {})
        args = quiet_parse(["--launch-arg", "b:=2", "--launch-arg", "a:=x.yaml"])
        self.assertEqual(list(args.launch_args.items()), [("b", "2"), ("a", "x.yaml")])
        for argv in (["--launch-arg", "a:=1", "--launch-arg", "a:=2"], ["--launch-arg", "a=1"],
                     ["--launch-arg", "robot:=x"], ["--launch-arg"]):
            with self.subTest(argv=argv):
                with self.assertRaises(SystemExit) as caught:
                    quiet_parse(argv)
                self.assertEqual(caught.exception.code, 2)

    def test_both_legs_get_the_same_launch_args_after_the_runner_arguments(self):
        gazebo = FakeGazebo()
        with gazebo.patched():
            ros_pair.main(["--scenario", "s1", "--launch-arg", "b:=2", "--launch-arg", "a:=x.yaml"])
        legs = gazebo.legs()
        self.assertEqual(len(legs), 2)
        for env in legs:
            self.assertTrue(env["LAUNCH_ARGS"].endswith("enforce_adaptive_attempt_timeout:=true b:=2 a:=x.yaml"),
                            env["LAUNCH_ARGS"])
            self.assertTrue(env["LAUNCH_ARGS"].startswith(f"policy_mode:={env['PAIR_MODE']} "))
            self.assertEqual(json.loads(env[ros_pair.LAUNCH_ARGS_ENV]), {"b": "2", "a": "x.yaml"})

    def test_without_launch_args_the_launch_line_is_unchanged(self):
        gazebo = FakeGazebo()
        with gazebo.patched():
            ros_pair.main(["--scenario", "s1"])
        for env in gazebo.legs():
            self.assertEqual(env["LAUNCH_ARGS"],
                             f"policy_mode:={env['PAIR_MODE']} request_timeout_s:=900.0 "
                             "robot:=carehome_delivery_robot doorway_look_first:=false "
                             "enforce_adaptive_attempt_timeout:=true")
            self.assertEqual(env[ros_pair.LAUNCH_ARGS_ENV], "{}")

    def test_batch_records_and_legs_carry_the_launch_args(self):
        gazebo = FakeGazebo()
        with gazebo.patched():
            ros_pair.main(["--scenario", "s1", "s4", "--launch-arg", "a:=1"])
            records = [json.loads(line) for line in
                       next(gazebo.outputs.glob("batch-*.jsonl")).read_text().splitlines()]
        self.assertEqual([r["launch_args"] for r in records], [{"a": "1"}] * 2)
        self.assertEqual([json.loads(env[ros_pair.LAUNCH_ARGS_ENV]) for env in gazebo.legs()], [{"a": "1"}] * 4)
        gazebo = FakeGazebo()
        with gazebo.patched():
            ros_pair.main(["--scenario", "s1", "s4"])
            records = [json.loads(line) for line in
                       next(gazebo.outputs.glob("batch-*.jsonl")).read_text().splitlines()]
        self.assertEqual([r["launch_args"] for r in records], [{}, {}])

    def test_pair_check_rejects_legs_with_different_launch_args(self):
        with TemporaryDirectory() as directory:
            root = Path(directory)

            def write(mode, **extra):
                path = root / mode / "run-1" / "manifest.json"
                path.parent.mkdir(parents=True, exist_ok=True)
                leg = dict(pair_id="pair", scenario="s1", world="care_home", requests=[], seed=1,
                           detector={}, tool_versions={}, git_revision="abc", git_dirty=False, rendering="egl",
                           robot="carehome_delivery_robot", doorway_look_first=False, trolley_clear_after_s=None,
                           policy=dict(mode=mode, enforce_adaptive_attempt_timeout=True, max_attempts=3),
                           started_at=0, ready_at=10, limit_seconds=910, **extra)
                path.write_text(json.dumps(leg))

            write("fixed_order", launch_args={"a": "1"})
            write("adaptive", launch_args={"a": "1"})
            verify_pair(root)
            write("adaptive", launch_args={"a": "2"})
            with self.assertRaisesRegex(RuntimeError, "different launch_args"):
                verify_pair(root)
            write("adaptive")  # an older manifest without the field has no extra arguments
            with self.assertRaisesRegex(RuntimeError, "different launch_args"):
                verify_pair(root)
            write("fixed_order", launch_args={})
            verify_pair(root)


class DirtyCheckoutTests(unittest.TestCase):
    def run_main(self, argv, dirty):
        gazebo = FakeGazebo()
        gazebo.git = {"git_revision": None if dirty is None else "abc", "git_dirty": dirty}
        stderr = io.StringIO()
        code = None
        with gazebo.patched(), contextlib.redirect_stderr(stderr):
            try:
                ros_pair.main(argv)
            except SystemExit as stop:
                code = stop.code
            outputs = sorted(p.name.split("-")[0] for p in gazebo.outputs.iterdir())
        return code, len(gazebo.legs()), outputs, stderr.getvalue()

    def test_a_pair_is_refused_when_the_checkout_has_uncommitted_changes(self):
        code, legs, outputs, message = self.run_main(["--scenario", "s1"], dirty=True)
        self.assertEqual((code, legs, outputs), (2, 0, []))
        self.assertIn("uncommitted changes", message)
        self.assertIn("--allow-dirty", message)

    def test_a_batch_is_refused_before_its_first_pair(self):
        code, legs, outputs, message = self.run_main(["--scenario", "s1", "s4", "--seeds", "1-2"], dirty=True)
        self.assertEqual((code, legs, outputs), (2, 0, []))
        self.assertIn("uncommitted changes", message)

    def test_allow_dirty_runs_anyway_with_a_warning(self):
        code, legs, outputs, message = self.run_main(["--scenario", "s1", "--allow-dirty"], dirty=True)
        self.assertEqual((code, legs, outputs), (None, 2, ["pair"]))
        self.assertIn("git_dirty: true", message)
        code, legs, outputs, _ = self.run_main(["--scenario", "s1", "s4", "--allow-dirty"], dirty=True)
        self.assertEqual((code, legs, outputs), (None, 4, ["batch", "pair", "pair"]))

    def test_a_clean_checkout_runs_without_a_message(self):
        for argv in (["--scenario", "s1"], ["--scenario", "s1", "--allow-dirty"]):
            code, legs, _, message = self.run_main(argv, dirty=False)
            self.assertEqual((code, legs, message), (None, 2, ""))

    def test_unknown_git_state_runs_with_a_warning(self):
        code, legs, _, message = self.run_main(["--scenario", "s1"], dirty=None)
        self.assertEqual((code, legs), (None, 2))
        self.assertIn("could not read the git state", message)

    def test_git_provenance_ignores_files_in_ignored_folders(self):
        from experiments.scenario_input import git_provenance

        def git(*command):
            subprocess.run(["git", "-c", "user.name=t", "-c", "user.email=t@example.com",
                            "-c", "commit.gpgsign=false", *command],
                           cwd=directory, check=True, capture_output=True)

        with TemporaryDirectory() as directory:
            root = Path(directory)
            git("init", "-q")
            (root / ".gitignore").write_text("log/\n")
            (root / "code.py").write_text("x = 1\n")
            git("add", ".")
            git("commit", "-q", "-m", "first")
            self.assertFalse(git_provenance(root)["git_dirty"])
            (root / "log").mkdir()
            (root / "log/launch.log").write_text("ignored\n")
            self.assertFalse(git_provenance(root)["git_dirty"])
            (root / "code.py").write_text("x = 2\n")
            self.assertTrue(git_provenance(root)["git_dirty"])
            git("commit", "-q", "-am", "second")
            (root / "new.py").write_text("")  # an untracked file that is not ignored counts
            self.assertTrue(git_provenance(root)["git_dirty"])


class LaunchLogFolderTests(unittest.TestCase):
    """verify_navigation.sh keeps its logs in CAREHOME_LOG_DIR when that is set."""

    SCRIPT = ROOT / "simulation/verify_navigation.sh"

    def log_dir(self, repo, **env):
        """Run only the script's log-folder lines and return the folder they choose."""
        text = self.SCRIPT.read_text()
        start = text.index('if [ -n "${CAREHOME_LOG_DIR:-}" ]; then')
        block = text[start:text.index("\nfi\n", start) + 4]
        result = subprocess.run(["bash", "-c", f'set -eo pipefail\nrepo_dir="$1"\n{block}\nprintf %s "$log_dir"',
                                 "bash", str(repo)], env={"PATH": ros_pair.os.environ["PATH"], **env},
                                capture_output=True, text=True, check=True)
        return Path(result.stdout)

    def test_logs_go_into_the_pair_folder_when_the_log_dir_is_set(self):
        with TemporaryDirectory() as directory:
            repo, leg = Path(directory) / "repo", Path(directory) / "pair-1" / "adaptive"
            (repo / "ros2_ws/log").mkdir(parents=True)
            leg.mkdir(parents=True)
            self.assertEqual(self.log_dir(repo, CAREHOME_LOG_DIR=str(leg)), leg / "navigation-check")
            self.assertTrue((leg / "navigation-check").is_dir())
            self.assertEqual(self.log_dir(repo, CAREHOME_LOG_DIR=str(leg)), leg / "navigation-check")  # reused
            self.assertEqual(list((repo / "ros2_ws/log").iterdir()), [])

    def test_standalone_use_still_makes_a_fresh_folder_under_the_workspace_log(self):
        with TemporaryDirectory() as directory:
            repo = Path(directory) / "repo"
            (repo / "ros2_ws/log").mkdir(parents=True)
            for env in ({}, {"CAREHOME_LOG_DIR": ""}):
                made = self.log_dir(repo, **env)
                self.assertEqual(made.parent.resolve(), (repo / "ros2_ws/log").resolve())
                self.assertRegex(made.name, r"^navigation-check\.\w{6}$")
                self.assertTrue(made.is_dir())
            self.assertEqual(len(list((repo / "ros2_ws/log").iterdir())), 2)

    def test_the_script_writes_and_reports_every_log_through_that_folder(self):
        text = self.SCRIPT.read_text()
        self.assertEqual(text.count("mktemp"), 1)
        for line in ('>"$log_dir/launch.log" 2>&1 &', 'tee "$log_dir/result.jsonl"',
                     'tail -n 40 "$log_dir/launch.log"', 'echo "Launch log: $log_dir/launch.log"'):
            self.assertIn(line, text)


if __name__ == "__main__":
    unittest.main()
