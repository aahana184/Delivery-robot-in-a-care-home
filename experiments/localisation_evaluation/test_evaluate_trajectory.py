import contextlib
import csv
import io
import json
import math
import os
import sys
import tempfile
import unittest
from pathlib import Path
from unittest import mock

from shapely.geometry import box, LineString

import summarise_trials
from evaluate_trajectory import (
    check_robot_matches,
    evaluate_navigation_outcome,
    find_goal,
    find_terminal_event,
    localisation_error,
    orientation_error,
    obstacle_clearance,
    path_tracking_error,
    snap_times_to_events
)
from robot_footprint import get_robot_footprint, resolve_robot


class TestTrajectoryEvaluation(unittest.TestCase):

    def test_coordinate_alignment(self):
        error = localisation_error(-3.1, -4.0, 0.0, 0.0)
        self.assertAlmostEqual(error, 0.0)

    def test_localisation_error(self):
        error = localisation_error(-2.8, -3.6, 0.0, 0.0)
        self.assertAlmostEqual(error, 0.5)

    def test_orientation_wrapping(self):
        error = orientation_error(
            math.radians(179),
            math.radians(-179)
        )
        self.assertAlmostEqual(math.degrees(error), 2.0)

    def test_obstacle_clearance(self):
        obstacles = [
            ("test_wall", box(1, -1, 2, 1))
        ]

        name, clearance = obstacle_clearance(
            0.0, 0.0, 0.0, obstacles
        )

        self.assertEqual(name, "test_wall")
        self.assertAlmostEqual(clearance, 0.962)

    def test_path_tracking_error(self):
        plans = [
            {
                "plan_id": 1,
                "time": 0.0,
                "geometry": LineString([(0, 0), (2, 0)])
            }
        ]

        error, plan_id = path_tracking_error(
            1.0, 0.3, 1.0, plans
        )

        self.assertAlmostEqual(error, 0.3)
        self.assertEqual(plan_id, 1)

    def test_replanning(self):
        plans = [
            {
                "plan_id": 1,
                "time": 0.0,
                "geometry": LineString([(0, 0), (2, 0)])
            },
            {
                "plan_id": 2,
                "time": 5.0,
                "geometry": LineString([(0, 1), (2, 1)])
            }
        ]

        error, plan_id = path_tracking_error(
            1.0, 0.8, 6.0, plans
        )

        self.assertAlmostEqual(error, 0.2)
        self.assertEqual(plan_id, 2)

    def test_no_available_plan(self):
        error, plan_id = path_tracking_error(
            1.0, 0.3, 1.0, []
        )

        self.assertIsNone(error)
        self.assertIsNone(plan_id)


class TestRobotFootprintAndClearance(unittest.TestCase):

    def test_custom_robot_footprint_is_the_proposal_body(self):
        footprint = get_robot_footprint("carehome_delivery_robot")

        self.assertAlmostEqual(footprint.area, 0.60 * 0.50)
        self.assertEqual(footprint.bounds, (-0.3, -0.25, 0.3, 0.25))

    def test_round_robot_footprint_uses_the_radius(self):
        footprint = get_robot_footprint("turtlebot3_burger")

        x_min, y_min, x_max, y_max = footprint.bounds
        self.assertAlmostEqual(x_max, -x_min, places=6)
        self.assertGreater(x_max, 0.05)
        self.assertAlmostEqual(x_max, y_max, places=6)

    def test_unknown_robot_is_refused(self):
        with self.assertRaises(ValueError):
            get_robot_footprint("not_a_robot")

    def test_clearance_uses_the_robot_footprint(self):
        # Wall face at x = 1. The custom robot reaches x = 0.3 when
        # facing the wall, so the gap is 0.7 m (the old box gave 0.962).
        obstacles = [("wall", box(1, -1, 2, 1))]
        footprint = get_robot_footprint("carehome_delivery_robot")

        name, clearance = obstacle_clearance(
            0.0, 0.0, 0.0, obstacles, footprint
        )

        self.assertEqual(name, "wall")
        self.assertAlmostEqual(clearance, 0.7)

    def test_clearance_follows_the_robot_heading(self):
        # Turned a quarter turn, the 0.25 m half-width faces the wall.
        obstacles = [("wall", box(1, -1, 2, 1))]
        footprint = get_robot_footprint("carehome_delivery_robot")

        _, clearance = obstacle_clearance(
            0.0, 0.0, math.pi / 2, obstacles, footprint
        )

        self.assertAlmostEqual(clearance, 0.75)

    def test_clearance_is_zero_when_touching_or_inside(self):
        obstacles = [("wall", box(0.2, -1, 2, 1))]
        footprint = get_robot_footprint("carehome_delivery_robot")

        _, clearance = obstacle_clearance(
            0.0, 0.0, 0.0, obstacles, footprint
        )

        self.assertEqual(clearance, 0.0)

    def test_nearest_obstacle_is_reported(self):
        obstacles = [
            ("far", box(5, -1, 6, 1)),
            ("near", box(1, -1, 2, 1))
        ]

        name, _ = obstacle_clearance(0.0, 0.0, 0.0, obstacles)

        self.assertEqual(name, "near")


class TestRobotChoice(unittest.TestCase):

    def resolve(self, cli_robot=None, env=None):
        with mock.patch.dict(os.environ):
            os.environ.pop("CAREHOME_ROBOT", None)

            if env is not None:
                os.environ["CAREHOME_ROBOT"] = env

            return resolve_robot(cli_robot)

    def test_robots_json_default_is_used_last(self):
        name, source = self.resolve()

        self.assertEqual(name, "carehome_delivery_robot")
        self.assertEqual(source, "robots.json default")

    def test_environment_variable_beats_the_default(self):
        name, source = self.resolve(env="turtlebot3_burger")

        self.assertEqual(name, "turtlebot3_burger")
        self.assertEqual(source, "CAREHOME_ROBOT")

    def test_robot_option_beats_the_environment_variable(self):
        name, source = self.resolve(
            cli_robot="carehome_delivery_robot", env="turtlebot3_burger"
        )

        self.assertEqual(name, "carehome_delivery_robot")
        self.assertEqual(source, "--robot option")

    def test_unknown_environment_robot_is_refused(self):
        with self.assertRaises(ValueError) as error:
            self.resolve(env="typo_robot")

        self.assertIn("CAREHOME_ROBOT", str(error.exception))


class TestRobotMismatch(unittest.TestCase):

    def make_dir(self, metadata):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)

        if metadata is not None:
            (Path(folder.name) / "metadata.json").write_text(
                json.dumps(metadata)
            )

        return Path(folder.name)

    def test_matching_robot_is_accepted(self):
        data_dir = self.make_dir({"robot": "turtlebot3_burger"})
        check_robot_matches(data_dir, "turtlebot3_burger")

    def test_different_robot_is_refused(self):
        data_dir = self.make_dir({"robot": "turtlebot3_burger"})

        with self.assertRaises(ValueError) as error:
            check_robot_matches(data_dir, "carehome_delivery_robot")

        self.assertIn("Robot mismatch", str(error.exception))

    def test_missing_metadata_is_refused(self):
        data_dir = self.make_dir(None)

        with self.assertRaises(ValueError) as error:
            check_robot_matches(data_dir, "turtlebot3_burger")

        self.assertIn("metadata is missing", str(error.exception))


def goal_event(goal_id, status, goal_stamp, received):
    return {
        "goal_id": goal_id,
        "status": status,
        "goal_stamp": goal_stamp,
        "received_sim_time": received
    }


EVENTS = [
    goal_event("aa", 2, 10.0, 10.1),
    goal_event("aa", 4, 10.0, 70.66),
    goal_event("bb", 2, 100.0, 100.1),
    goal_event("bb", 6, 100.0, 130.0)
]


class TestEventTimeMatching(unittest.TestCase):

    def make_dir(self, events):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        data_dir = Path(folder.name)

        if events is not None:
            (data_dir / "navigation_events.jsonl").write_text(
                "".join(json.dumps(event) + "\n" for event in events)
            )

        return data_dir

    def test_exact_start_matches(self):
        self.assertEqual(find_goal(EVENTS, 10.0), ("aa", 10.0))

    def test_hand_typed_start_a_little_off_still_matches(self):
        # 0.3 s away was silently UNKNOWN before.
        self.assertEqual(find_goal(EVENTS, 10.3), ("aa", 10.0))
        self.assertEqual(find_goal(EVENTS, 99.6), ("bb", 100.0))

    def test_start_too_far_away_names_the_nearest_times(self):
        with self.assertRaises(ValueError) as error:
            find_goal(EVENTS, 50.0)

        message = str(error.exception)
        self.assertIn("50.000", message)
        self.assertIn("10.000", message)
        self.assertIn("100.000", message)

    def test_two_goals_with_the_same_start_are_ambiguous(self):
        events = EVENTS + [goal_event("cc", 2, 10.0, 10.2)]

        with self.assertRaises(ValueError):
            find_goal(events, 10.0)

    def test_hand_typed_end_a_little_off_still_matches(self):
        event = find_terminal_event(EVENTS, "aa", 70.9)

        self.assertEqual(event["status"], 4)

    def test_end_too_far_away_names_the_finish_times(self):
        with self.assertRaises(ValueError) as error:
            find_terminal_event(EVENTS, "aa", 90.0)

        self.assertIn("70.660", str(error.exception))

    def test_goal_that_never_finished_has_no_terminal_event(self):
        events = [goal_event("aa", 2, 10.0, 10.1)]

        self.assertIsNone(find_terminal_event(events, "aa", 50.0))

    def test_snap_returns_the_recorded_times(self):
        data_dir = self.make_dir(EVENTS)

        start, end = snap_times_to_events(data_dir, 10.2, 70.5)

        self.assertEqual(start, 10.0)
        self.assertEqual(end, 70.66)

    def test_snap_keeps_typed_times_without_an_events_file(self):
        data_dir = self.make_dir(None)

        self.assertEqual(
            snap_times_to_events(data_dir, 10.2, 70.5), (10.2, 70.5)
        )

    def test_outcome_is_found_with_off_by_a_little_times(self):
        data_dir = self.make_dir(EVENTS)

        outcome = evaluate_navigation_outcome(
            data_dir, [], 10.2, 70.5, None
        )

        self.assertEqual(outcome["navigation_status"], "SUCCEEDED")

    def test_outcome_reports_aborted(self):
        data_dir = self.make_dir(EVENTS)

        outcome = evaluate_navigation_outcome(
            data_dir, [], 100.0, 130.0, None
        )

        self.assertEqual(outcome["navigation_status"], "ABORTED")

    def test_outcome_is_unknown_without_an_events_file(self):
        data_dir = self.make_dir(None)

        outcome = evaluate_navigation_outcome(
            data_dir, [], 10.0, 70.0, None
        )

        self.assertEqual(outcome["navigation_status"], "UNKNOWN")


class TestRecorderWarnings(unittest.TestCase):
    """record_trajectory needs ROS, so ROS is replaced by stand-ins."""

    @classmethod
    def setUpClass(cls):
        class FakeNode:
            pass

        fakes = {
            name: mock.MagicMock() for name in (
                "rclpy", "rclpy.time", "rclpy.duration",
                "rclpy.parameter", "rclpy.qos", "tf2_msgs",
                "tf2_msgs.msg", "nav_msgs", "nav_msgs.msg", "tf2_ros",
                "action_msgs", "action_msgs.msg"
            )
        }
        fakes["rclpy.node"] = mock.MagicMock(Node=FakeNode)

        with mock.patch.dict(sys.modules, fakes):
            sys.modules.pop("record_trajectory", None)
            import record_trajectory
            cls.module = record_trajectory

        sys.modules.pop("record_trajectory", None)

    def test_complete_recording_has_no_problems(self):
        self.assertEqual(
            self.module.recording_problems(100, 100, 3), []
        )

    def test_missing_estimated_pose_is_reported(self):
        problems = self.module.recording_problems(100, 0, 3)

        self.assertEqual(len(problems), 1)
        self.assertIn("estimated pose", problems[0])

    def test_missing_plan_is_reported(self):
        problems = self.module.recording_problems(100, 100, 0)

        self.assertEqual(len(problems), 1)
        self.assertIn("plan", problems[0])

    def test_both_missing_are_reported(self):
        self.assertEqual(
            len(self.module.recording_problems(100, 0, 0)), 2
        )

    def close_with(self, samples, matched, plans):
        recorder = self.module.TrajectoryRecorder.__new__(
            self.module.TrajectoryRecorder
        )
        recorder.process_samples = lambda force=False: None
        recorder.trajectory_file = mock.MagicMock()
        recorder.plan_file = mock.MagicMock()
        recorder.events_file = mock.MagicMock()
        recorder.time_reset_detected = False
        recorder.sample_count = samples
        recorder.matched_count = matched
        recorder.unmatched_count = samples - matched
        recorder.plan_count = plans

        output = io.StringIO()
        with contextlib.redirect_stdout(output):
            recorder.close()

        return output.getvalue()

    def test_close_says_complete_only_when_nothing_is_missing(self):
        self.assertIn("Recording complete", self.close_with(50, 50, 2))

    def test_close_does_not_say_complete_when_data_is_missing(self):
        text = self.close_with(50, 0, 0)

        self.assertNotIn("Recording complete", text)
        self.assertIn("WARNING", text)
        self.assertIn("estimated pose", text)
        self.assertIn("no plan", text)


class TestTrialSummary(unittest.TestCase):

    TRIALS = ["trial_a", "trial_b", "trial_c"]

    def write_trial(self, results_dir, trial, status, error_m):
        folder = results_dir / trial
        folder.mkdir(parents=True)

        rows = [
            ("navigation_status", "value", status),
            ("robot", "value", "carehome_delivery_robot"),
            ("localisation_error_m", "mean", error_m),
            ("localisation_error_m", "rmse", ""),
            ("within_goal_tolerance", "value", 1),
            ("inside_room", "value", 1)
        ]

        with (folder / "summary_metrics.csv").open("w", newline="") as f:
            writer = csv.writer(f)
            writer.writerow(["metric", "statistic", "value"])
            writer.writerows(rows)

    def run_summary(self, trials):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        results_dir = Path(folder.name)

        for trial, status, error_m in trials:
            self.write_trial(results_dir, trial, status, error_m)

        with mock.patch.object(summarise_trials, "RESULTS_DIR", results_dir), \
                mock.patch.object(summarise_trials, "TRIALS", self.TRIALS), \
                contextlib.redirect_stdout(io.StringIO()):
            summarise_trials.main()

        path = results_dir / "delivery_combined" / "combined_trial_metrics.csv"
        with path.open() as file:
            return {row["metric"]: row for row in csv.DictReader(file)}

    def test_load_trial_reads_numbers_text_and_blanks(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        results_dir = Path(folder.name)
        self.write_trial(results_dir, "trial_a", "SUCCEEDED", 0.07)

        with mock.patch.object(summarise_trials, "RESULTS_DIR", results_dir):
            data = summarise_trials.load_trial("trial_a")

        self.assertEqual(data[("navigation_status", "value")], "SUCCEEDED")
        self.assertAlmostEqual(data[("localisation_error_m", "mean")], 0.07)
        self.assertIsNone(data[("localisation_error_m", "rmse")])

    def test_missing_trial_gives_empty_data(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)

        with mock.patch.object(
            summarise_trials, "RESULTS_DIR", Path(folder.name)
        ), contextlib.redirect_stdout(io.StringIO()):
            self.assertEqual(summarise_trials.load_trial("nothing"), {})

    def test_combined_mean_and_spread_use_cm(self):
        rows = self.run_summary([
            ("trial_a", "SUCCEEDED", 0.06),
            ("trial_b", "SUCCEEDED", 0.08),
            ("trial_c", "SUCCEEDED", 0.10)
        ])

        row = rows["Mean localisation error (cm)"]

        self.assertEqual(float(row["mean"]), 8.0)
        self.assertEqual(float(row["sample_std"]), 2.0)
        self.assertEqual(row["valid_trials"], "3")
        self.assertEqual(rows["Navigation status"]["successful_outcomes"], "3")

    def test_failed_trial_is_left_out_of_the_averages(self):
        rows = self.run_summary([
            ("trial_a", "SUCCEEDED", 0.06),
            ("trial_b", "ABORTED", 0.50),
            ("trial_c", "SUCCEEDED", 0.10)
        ])

        row = rows["Mean localisation error (cm)"]

        self.assertEqual(float(row["mean"]), 8.0)
        self.assertEqual(row["valid_trials"], "2")
        self.assertEqual(rows["Navigation status"]["successful_outcomes"], "2")

    def test_goal_attainment_counts_aborted_trials_as_outcomes(self):
        rows = self.run_summary([
            ("trial_a", "SUCCEEDED", 0.06),
            ("trial_b", "ABORTED", 0.50),
            ("trial_c", "UNKNOWN", 0.10)
        ])

        row = rows["Physical goal attainment (%)"]

        self.assertEqual(row["valid_trials"], "2")
        self.assertEqual(row["successful_outcomes"], "2")


if __name__ == "__main__":
    unittest.main(verbosity=2)