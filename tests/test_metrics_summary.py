"""Tests for the paired-experiment summary in experiments/metrics.py."""
import contextlib
import csv
import io
import json
import tempfile
import unittest
from pathlib import Path
from statistics import stdev
from unittest.mock import patch

from experiments import metrics
from experiments.metrics import aggregate, calculate, paired_differences
from experiments.ros_pair import verify_pair
from experiments.run_pair import run
from experiments.scenario_input import load
from task_manager.policy import PolicyConfig

# summary.csv columns before the new ones were added; they must keep their order.
OLD_COLUMNS = [
    "folder", "run_id", "pair_id", "scenario", "policy", "backend", "world", "robot",
    "doorway_look_first", "seed", "admitted", "delivered", "unfinished", "failed", "rejected",
    "cancelled", "success_rate", "run_completion_seconds", "delivery_completion_seconds",
    "started_at", "ready_at", "stopped_at", "last_event_at", "stop_reason", "urgent_admitted",
    "urgent_delivered", "urgent_success_rate", "urgent_mean_delay_seconds", "urgent_nonterminal",
    "closest_person_centre_m", "closest_person_clearance_m", "person_waits", "urgent_failed",
    "urgent_rejected", "urgent_cancelled"]
NEW_COLUMNS = [
    "last_delivery_seconds", "all_terminal_seconds", "postponements", "cancellations",
    "goals_submitted", "staff_alerts", "delivery_order", "served_in_priority_order",
    "s3_room_2_after_removal"]
# Added after NEW_COLUMNS: arrival checks, postponement causes, the detector and the variant.
LATEST_COLUMNS = [
    "arrivals_checked", "delivered_inside_room", "mean_arrival_error_m", "max_arrival_error_m",
    "postponed_detector", "postponed_no_path", "postponed_timeout", "postponed_nav2_timeout",
    "postponed_other", "first_blockage_seconds", "detector_blocked_reports", "detector_false_alarms",
    "variant"]
SUMMARY_COLUMNS = OLD_COLUMNS + NEW_COLUMNS + LATEST_COLUMNS
REQUEST_COLUMNS = [
    "folder", "run_id", "pair_id", "scenario", "policy", "backend", "world", "robot",
    "doorway_look_first", "seed", "request_id", "room", "priority", "created_at", "admitted_at",
    "state", "terminal_at", "observed_seconds", "completion_seconds", "arrival_error_m", "inside_room"]
# paired_differences.csv rows after a setting's pairs.
SUMMARY_ROWS = ["mean", "sd", "n", "adaptive_lower", "equal", "adaptive_higher"]
# The scenario requests: urgent Room 2, then Room 1, then Room 3.
REQUESTS = (("r1", "room_2", 3), ("r2", "room_1", 2), ("r3", "room_3", 1))


def accepted(t, key, room, priority, created_at=None):
    return [(t, "request_accepted", key, {"destination_id": room, "priority": priority,
                                          "created_at": t if created_at is None else created_at}),
            (t, "state_changed", key, {"new_state": "PENDING"})]


def submitted(t, key):
    return [(t, "goal_submitted", key, {})]


def became(t, key, state):
    return [(t, "state_changed", key, {"new_state": state})]


def observed(t, key, status):
    """A detector report the adaptive task manager accepted, as core.on_blockage logs it."""
    return [(t, "blockage_observed", key, {
        "observation_id": f"progress_detector-{key}-{t}", "source": "progress_detector",
        "status": status, "observed_at": round(t - 0.1, 3), "valid_until": round(t + 2.9, 3)})]


def ignored(t):
    """A detector report the task manager did not use, as the ROS adapter logs it (no status)."""
    return [(t, "blockage_ignored", None, {"attempt_id": "run/navigation/1",
                                           "reason": "stale_inapplicable_or_policy_disabled"},
             "task_manager_ros")]


def cancelled_for(t, key, reason):
    return became(t, key, "CANCELLING") + [(t, "cancellation_requested", key, {"reason": reason})]


def postponed(t, key, reason, priority=3):
    """An adaptive postponement as core._postpone logs it."""
    details = {"next_eligible_at": t + 20, "priority": priority}
    if reason is not None:
        details["reason"] = reason
    return became(t, key, "POSTPONED") + [(t, "request_postponed", key, details)]


def arrival(room, at, error_m, inside_room, goal=(4.0, 2.0)):
    """One manifest "arrivals" entry as ros_pair.run_single records it."""
    return dict(room=room, at=at, x=goal[0] + error_m, y=goal[1], goal_x=goal[0], goal_y=goal[1],
                error_m=error_m, inside_room=inside_room)


def s4_adaptive():
    """Events modelled on the Gazebo S4 adaptive run of pair 948a81...: Room 2 stays blocked.

    Readiness at 16 s, the detector first says BLOCKED at 94 s, Room 2 is
    postponed twice for persistent blockage and fails on its third attempt.
    """
    events = [(0, "run_started", None, {}), (16, "ownership_changed", None, {"ready": True})]
    for key, room, priority in (("s4-r1", "room_2", 3), ("s4-r2", "room_1", 2), ("s4-r3", "room_3", 1)):
        events += accepted(16, key, room, priority)
    events += submitted(16.1, "s4-r1") + observed(17, "s4-r1", "PROGRESS")
    events += observed(94, "s4-r1", "BLOCKED") + observed(95, "s4-r1", "BLOCKED")
    events += observed(104, "s4-r1", "PROGRESS") + observed(117, "s4-r1", "BLOCKED")
    events += observed(118, "s4-r1", "BLOCKED")
    events += cancelled_for(136.9, "s4-r1", "persistent_blockage")
    events += postponed(136.93, "s4-r1", "persistent_blockage")
    events += submitted(137, "s4-r2") + observed(138, "s4-r2", "PROGRESS") + became(213.55, "s4-r2", "DELIVERED")
    events += submitted(213.61, "s4-r1") + observed(249, "s4-r1", "BLOCKED")
    events += cancelled_for(268.96, "s4-r1", "persistent_blockage")
    events += postponed(268.98, "s4-r1", "persistent_blockage")
    events += submitted(269.06, "s4-r3") + became(345.41, "s4-r3", "DELIVERED")
    events += submitted(345.45, "s4-r1") + observed(356, "s4-r1", "BLOCKED") + observed(357, "s4-r1", "UNKNOWN")
    events += cancelled_for(389.99, "s4-r1", "persistent_blockage") + became(390.02, "s4-r1", "FAILED")
    events += [(390.02, "failure", "s4-r1", {"reason": "attempt_budget_exhausted"}),
               (390.02, "staff_alert", "s4-r1", {"reason": "attempt_budget_exhausted"})]
    return events


def deliveries(*steps):
    """Events for a run where every request arrives at 0 and is sent then finished in turn."""
    events = [(0, "run_started", None, {"policy_config": {"mode": "adaptive"}}),
              (0, "ownership_changed", None, {"ready": True})]
    for key, room, priority in REQUESTS:
        events += accepted(0, key, room, priority)
    for t, key, state in steps:
        events += submitted(t, key) + became(t, key, state)
    return events


def write_run(root, events, *, pair_id="pair", policy="adaptive", layout="gazebo", **manifest):
    """Save one run as the runners do; return the events.jsonl path."""
    run_id = f"{pair_id}-{policy}"
    pair_folder = root / f"pair-{pair_id}"
    folder = (pair_folder / policy if layout == "gazebo" else pair_folder) / f"run-{policy}"
    folder.mkdir(parents=True)
    lines = []
    for number, (t, kind, key, details, *source) in enumerate(events, start=1):
        if kind == "run_started":
            details = {"policy_config": {"mode": policy}}
        lines.append(json.dumps(dict(run_id=run_id, source=source[0] if source else "task_manager",
                                     sequence=number, timestamp=t, event_type=kind, request_id=key,
                                     attempt_id=None, details=details)))
    path = folder / "events.jsonl"
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")
    data = dict(pair_id=pair_id, run_id=run_id, scenario="s1", backend="gazebo_nav2",
                policy={"mode": policy}, started_at=0, ready_at=0, limit_seconds=1000,
                stopped_at=max(e[0] for e in events), stop_reason="all_requests_terminal")
    data.update(manifest)
    (folder / "manifest.json").write_text(json.dumps(data), encoding="utf-8")
    return path


def read_csv(path):
    with path.open(encoding="utf-8-sig", newline="") as stream:
        return list(csv.DictReader(stream))


def run_main(input_folder, output_folder):
    """Run the command line; return (exit code, printed output, printed errors)."""
    out, err = io.StringIO(), io.StringIO()
    argv = ["metrics", "--input", str(input_folder), "--output", str(output_folder)]
    code = 0
    with patch("sys.argv", argv), contextlib.redirect_stdout(out), contextlib.redirect_stderr(err):
        try:
            metrics.main()
        except SystemExit as exit_:
            code = exit_.code
    return code, out.getvalue(), err.getvalue()


class NewSummaryColumnsTests(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.root = Path(self.directory.name)

    def tearDown(self):
        self.directory.cleanup()

    def summary(self, events, **manifest):
        return calculate(write_run(self.root, events, **manifest))[0]

    def test_existing_columns_keep_their_order_and_new_ones_follow(self):
        summary = self.summary(deliveries((10, "r1", "DELIVERED"), (20, "r2", "DELIVERED"),
                                          (30, "r3", "DELIVERED")))
        self.assertEqual(list(summary), SUMMARY_COLUMNS)

    def test_times_when_only_some_requests_are_delivered(self):
        # S4: the urgent Room 2 request fails; the other two are delivered.
        summary = self.summary(deliveries((40, "r2", "DELIVERED"), (70, "r3", "DELIVERED"),
                                          (100, "r1", "FAILED")), ready_at=10)
        self.assertIsNone(summary["delivery_completion_seconds"])
        self.assertIsNone(summary["run_completion_seconds"])
        self.assertEqual(summary["last_delivery_seconds"], 60)
        self.assertEqual(summary["all_terminal_seconds"], 90)

    def test_times_match_the_old_column_when_everything_is_delivered(self):
        summary = self.summary(deliveries((10, "r1", "DELIVERED"), (20, "r2", "DELIVERED"),
                                          (30, "r3", "DELIVERED")))
        self.assertEqual(summary["delivery_completion_seconds"], 30)
        self.assertEqual(summary["last_delivery_seconds"], 30)
        self.assertEqual(summary["all_terminal_seconds"], 30)

    def test_times_are_empty_when_nothing_is_delivered_or_a_request_never_finished(self):
        # S6: nothing delivered, every request failed.
        failed = self.summary(deliveries((10, "r1", "FAILED"), (20, "r2", "FAILED"),
                                         (30, "r3", "FAILED")), pair_id="all-failed")
        self.assertIsNone(failed["last_delivery_seconds"])
        self.assertEqual(failed["all_terminal_seconds"], 30)
        # Room 3 is still waiting when the run stops.
        unfinished = self.summary(deliveries((10, "r1", "DELIVERED"), (20, "r2", "FAILED")),
                                  pair_id="unfinished", stop_reason="run_limit")
        self.assertEqual(unfinished["last_delivery_seconds"], 10)
        self.assertIsNone(unfinished["all_terminal_seconds"])

    def test_counts_use_the_core_event_types_and_the_run_cutoff(self):
        events = deliveries((10, "r1", "DELIVERED"))
        events += [(12, "cancellation_requested", "r2", {"reason": "persistent_blockage"}),
                   (13, "state_changed", "r2", {"new_state": "POSTPONED"}),
                   (13, "request_postponed", "r2", {"reason": "persistent_blockage"}),
                   (14, "staff_alert", "r3", {"reason": "request_timeout"}),
                   # The ROS adapter raises its own staff alert when it faults.
                   (15, "staff_alert", None, {"reason": "adapter_fault"}, "task_manager_ros"),
                   (15, "admission_rejected", None, {"reason": "bad"}, "task_manager_ros"),
                   # After the cutoff (stopped_at 20): not counted.
                   (25, "goal_submitted", "r2", {}),
                   (25, "staff_alert", "r2", {"reason": "late"})]
        summary = self.summary(events, stopped_at=20, stop_reason="run_limit")
        self.assertEqual((summary["postponements"], summary["cancellations"],
                          summary["goals_submitted"], summary["staff_alerts"]), (1, 1, 1, 2))

    def test_counts_on_real_mock_runs(self):
        data, requests = load("s4")
        path = run("s4", "s4", "adaptive", PolicyConfig(), (data, requests), output=self.root)
        events = [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines()]
        summary, _ = calculate(path)
        for kind, column in (("request_postponed", "postponements"),
                             ("cancellation_requested", "cancellations"),
                             ("goal_submitted", "goals_submitted"), ("staff_alert", "staff_alerts")):
            self.assertEqual(summary[column], sum(e["event_type"] == kind for e in events), kind)
        self.assertGreater(summary["postponements"], 0)
        self.assertEqual(summary["staff_alerts"], 1)  # The urgent Room 2 request failed.

    def test_delivery_order_in_priority_order(self):
        summary = self.summary(deliveries((10, "r1", "DELIVERED"), (20, "r2", "DELIVERED"),
                                          (30, "r3", "DELIVERED")))
        self.assertEqual(summary["delivery_order"], "room_2>room_1>room_3")
        self.assertIs(summary["served_in_priority_order"], True)

    def test_out_of_order_delivery_is_reordering(self):
        summary = self.summary(deliveries((10, "r2", "DELIVERED"), (20, "r1", "DELIVERED"),
                                          (30, "r3", "DELIVERED")))
        self.assertEqual(summary["delivery_order"], "room_1>room_2>room_3")
        self.assertIs(summary["served_in_priority_order"], False)

    def test_order_follows_the_log_when_times_are_equal(self):
        summary = self.summary(deliveries((10, "r2", "DELIVERED"), (10, "r1", "DELIVERED"),
                                          (10, "r3", "DELIVERED")))
        self.assertEqual(summary["delivery_order"], "room_1>room_2>room_3")

    def test_a_postponement_is_reordering_even_if_the_order_looks_right(self):
        events = deliveries() + submitted(5, "r1") + became(8, "r1", "POSTPONED")
        events += [(8, "request_postponed", "r1", {"reason": "persistent_blockage"})]
        for t, key in ((10, "r1"), (20, "r2"), (30, "r3")):
            events += submitted(t, key) + became(t, key, "DELIVERED")
        summary = self.summary(events)
        self.assertEqual(summary["postponements"], 1)
        self.assertEqual(summary["delivery_order"], "room_2>room_1>room_3")
        self.assertIs(summary["served_in_priority_order"], False)

    def test_skipped_request_that_still_fails_does_not_count(self):
        # Only delivered requests are compared: Room 2 failed, the rest kept their order.
        summary = self.summary(deliveries((10, "r1", "FAILED"), (20, "r2", "DELIVERED"),
                                          (30, "r3", "DELIVERED")))
        self.assertEqual(summary["delivery_order"], "room_1>room_3")
        self.assertIs(summary["served_in_priority_order"], True)

    def test_late_urgent_request_is_not_reordering(self):
        # S5: two priority-2 requests at 0; the urgent one arrives at 30 while Room 1 is under way.
        events = [(0, "run_started", None, {}), (0, "ownership_changed", None, {"ready": True})]
        events += accepted(0, "s5-r1", "room_1", 2) + accepted(0, "s5-r2", "room_3", 2)
        events += submitted(0, "s5-r1") + accepted(30, "s5-r3", "room_2", 3)
        events += became(40, "s5-r1", "DELIVERED") + submitted(40, "s5-r3") + became(80, "s5-r3", "DELIVERED")
        events += submitted(80, "s5-r2") + became(120, "s5-r2", "DELIVERED")
        summary = self.summary(events)
        self.assertEqual(summary["delivery_order"], "room_1>room_2>room_3")
        self.assertIs(summary["served_in_priority_order"], True)
        # Had Room 3 gone first, the equal-priority tie-break by request ID was broken.
        events = [(0, "run_started", None, {}), (0, "ownership_changed", None, {"ready": True})]
        events += accepted(0, "s5-r1", "room_1", 2) + accepted(0, "s5-r2", "room_3", 2)
        events += submitted(0, "s5-r2") + became(40, "s5-r2", "DELIVERED")
        events += submitted(40, "s5-r1") + became(80, "s5-r1", "DELIVERED")
        self.assertIs(self.summary(events, pair_id="tie")["served_in_priority_order"], False)

    def test_later_retry_of_a_request_does_not_move_its_pick_time(self):
        # Fixed order keeps retrying Room 2. Room 1 arrives in between and must wait,
        # even though Room 2's successful attempt was sent after Room 1 arrived.
        events = [(0, "run_started", None, {}), (0, "ownership_changed", None, {"ready": True})]
        events += accepted(0, "r1", "room_2", 2) + submitted(0, "r1")
        events += accepted(5, "r2", "room_1", 3) + submitted(30, "r1")
        events += became(40, "r1", "DELIVERED") + submitted(40, "r2") + became(60, "r2", "DELIVERED")
        summary = self.summary(events, policy="fixed_order")
        self.assertEqual(summary["delivery_order"], "room_2>room_1")
        self.assertIs(summary["served_in_priority_order"], True)

    def test_order_columns_are_empty_when_nothing_is_delivered(self):
        summary = self.summary(deliveries((10, "r1", "FAILED"), (20, "r2", "FAILED"),
                                          (30, "r3", "FAILED")))
        self.assertEqual(summary["delivery_order"], "")
        self.assertIsNone(summary["served_in_priority_order"])

    def test_priority_order_on_real_mock_s3_runs(self):
        data, requests = load("s3", simulate_trolley=True)
        results = {}
        for mode in ("fixed_order", "adaptive"):
            summary, _ = calculate(run("s3", "s3", mode, PolicyConfig(), (data, requests), output=self.root))
            results[mode] = summary
        # Fixed order waits for the trolley and keeps the priority order.
        self.assertEqual(results["fixed_order"]["delivery_order"], "room_2>room_1>room_3")
        self.assertEqual(results["fixed_order"]["postponements"], 0)
        self.assertIs(results["fixed_order"]["served_in_priority_order"], True)
        # Adaptive postpones the blocked urgent request: that is reordering.
        self.assertGreater(results["adaptive"]["postponements"], 0)
        self.assertIs(results["adaptive"]["served_in_priority_order"], False)

    def test_s3_room_2_after_removal(self):
        events = deliveries((10, "r1", "DELIVERED"))
        cases = (({"r1": True, "r4": True}, True), ({"r1": True, "r4": False}, False),
                 ({}, None), (None, None))
        for number, (value, expected) in enumerate(cases):
            with self.subTest(value=value):
                extra = {} if value is None else {"room_2_delivered_after_removal": value}
                summary = self.summary(events, pair_id=f"s3-{number}", **extra)
                self.assertIs(summary["s3_room_2_after_removal"], expected)


def fake_summary(policy="adaptive", robot="carehome_delivery_robot", look_first=True,
                 backend="gazebo_nav2", pair_id="p", variant="", **values):
    """A summary.csv row with only the fields aggregation uses; metrics default to empty."""
    row = dict(pair_id=pair_id, scenario="s3", policy=policy, backend=backend, world="care_home_blocked",
               robot=robot, doorway_look_first=look_first, seed=1, variant=variant)
    row.update(dict.fromkeys(metrics.COMPARED))
    row.update(values)
    return row


class AggregateTests(unittest.TestCase):
    summary = staticmethod(fake_summary)

    def test_statistics_skip_empty_values_and_count_them(self):
        runs = [self.summary(success_rate=1.0, delivery_completion_seconds=100, urgent_mean_delay_seconds=50),
                self.summary(success_rate=2 / 3, delivery_completion_seconds=None, urgent_mean_delay_seconds=70),
                self.summary(success_rate=1.0, delivery_completion_seconds=120, urgent_mean_delay_seconds=60)]
        [row] = aggregate(runs)
        self.assertEqual(row["n"], 3)
        self.assertEqual((row["delivery_completion_seconds_n"], row["delivery_completion_seconds_mean"],
                          row["delivery_completion_seconds_min"], row["delivery_completion_seconds_max"]),
                         (2, 110, 100, 120))
        self.assertAlmostEqual(row["delivery_completion_seconds_sd"], stdev([100, 120]))
        self.assertAlmostEqual(row["success_rate_mean"], 8 / 9)
        self.assertEqual(row["urgent_mean_delay_seconds_sd"], 10)
        self.assertEqual((row["closest_person_centre_m_n"], row["closest_person_centre_m_mean"],
                          row["closest_person_centre_m_sd"], row["closest_person_centre_m_min"]),
                         (0, None, None, None))

    def test_one_value_has_no_standard_deviation(self):
        [row] = aggregate([self.summary(last_delivery_seconds=40)])
        self.assertEqual((row["last_delivery_seconds_n"], row["last_delivery_seconds_mean"]), (1, 40))
        self.assertIsNone(row["last_delivery_seconds_sd"])

    def test_different_settings_are_kept_apart(self):
        runs = [self.summary(), self.summary(policy="fixed_order"), self.summary(look_first=False),
                self.summary(robot="turtlebot3_burger"), self.summary(robot=None, look_first=None),
                self.summary(robot=None, look_first=None, backend="deterministic_mock"),
                self.summary()]
        rows = aggregate(runs)
        self.assertEqual(len(rows), 6)
        self.assertEqual(sorted(row["n"] for row in rows), [1, 1, 1, 1, 1, 2])


class PairedDifferenceTests(unittest.TestCase):
    summary = staticmethod(fake_summary)

    def test_adaptive_minus_fixed_order_then_mean_sd_and_n(self):
        runs = [self.summary("fixed_order", pair_id="a", success_rate=2 / 3, last_delivery_seconds=300),
                self.summary("adaptive", pair_id="a", success_rate=1.0, last_delivery_seconds=200),
                self.summary("fixed_order", pair_id="b", success_rate=1.0, last_delivery_seconds=320),
                self.summary("adaptive", pair_id="b", success_rate=1.0, last_delivery_seconds=None)]
        rows, notes = paired_differences(runs)
        self.assertEqual(notes, [])
        self.assertEqual([(r["row_type"], r["pair_id"]) for r in rows],
                         [("pair", "a"), ("pair", "b")] + [(name, "") for name in SUMMARY_ROWS])
        self.assertAlmostEqual(rows[0]["success_rate_difference"], 1 / 3)
        self.assertEqual(rows[0]["last_delivery_seconds_difference"], -100)
        self.assertIsNone(rows[1]["last_delivery_seconds_difference"])
        mean_row, sd_row, n_row = rows[2:5]
        self.assertAlmostEqual(mean_row["success_rate_difference"], 1 / 6)
        self.assertAlmostEqual(sd_row["success_rate_difference"], stdev([1 / 3, 0]))
        self.assertEqual((n_row["success_rate_difference"], n_row["last_delivery_seconds_difference"],
                          n_row["closest_person_centre_m_difference"]), (2, 1, 0))
        self.assertEqual(mean_row["last_delivery_seconds_difference"], -100)
        self.assertIsNone(sd_row["last_delivery_seconds_difference"])
        self.assertEqual((mean_row["scenario"], mean_row["robot"], mean_row["doorway_look_first"]),
                         ("s3", "carehome_delivery_robot", True))

    def test_a_pair_counts_only_with_both_valid_legs_and_matching_settings(self):
        runs = [self.summary("fixed_order", pair_id="good", success_rate=1.0),
                self.summary("adaptive", pair_id="good", success_rate=1.0),
                self.summary("fixed_order", pair_id="one-leg", success_rate=0.0),
                self.summary("baseline", pair_id="legacy"), self.summary("adaptive", pair_id="legacy"),
                self.summary("fixed_order", pair_id="mixed"),
                self.summary("adaptive", pair_id="mixed", look_first=False)]
        rows, notes = paired_differences(runs)
        self.assertEqual([r["pair_id"] for r in rows if r["row_type"] == "pair"], ["good"])
        self.assertEqual(next(r for r in rows if r["row_type"] == "n")["success_rate_difference"], 1)
        self.assertEqual(len(notes), 3)
        self.assertIn("legacy", notes[0])
        self.assertIn("different doorway_look_first", notes[1])
        self.assertIn("one-leg", notes[2])
        self.assertIn("found fixed_order", notes[2])

    def test_a_pair_the_runner_check_rejects_is_left_out(self):
        runs = [self.summary("fixed_order", pair_id="same", run_id="s-f"),
                self.summary("adaptive", pair_id="same", run_id="s-a"),
                self.summary("fixed_order", pair_id="new-code", run_id="n-f"),
                self.summary("adaptive", pair_id="new-code", run_id="n-a"),
                self.summary("fixed_order", pair_id="mock", run_id="m-f"),
                self.summary("adaptive", pair_id="mock", run_id="m-a")]
        base = dict(git_revision="abc", git_dirty=False, requests=[])
        settings = {"s-f": base, "s-a": dict(base), "n-f": base, "n-a": dict(base, git_revision="def"),
                    "m-f": None, "m-a": None}
        rows, notes = paired_differences(runs, settings)
        self.assertEqual([r["pair_id"] for r in rows if r["row_type"] == "pair"], ["mock", "same"])
        self.assertEqual(notes, ["Pair new-code left out of paired differences: its runs have "
                                 "different git_revision"])

    def test_settings_get_their_own_summary_rows(self):
        runs = [self.summary("fixed_order", pair_id="look", success_rate=0.0),
                self.summary("adaptive", pair_id="look", success_rate=1.0),
                self.summary("fixed_order", pair_id="no-look", look_first=False, success_rate=1.0),
                self.summary("adaptive", pair_id="no-look", look_first=False, success_rate=1.0)]
        rows, _ = paired_differences(runs)
        means = {r["doorway_look_first"]: r["success_rate_difference"] for r in rows if r["row_type"] == "mean"}
        self.assertEqual(means, {False: 0, True: 1})


class CommandLineTests(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.root = Path(self.directory.name)
        self.input = self.root / "outputs"
        self.output = self.root / "results"

    def tearDown(self):
        self.directory.cleanup()

    def mock_pair(self, scenario):
        data, requests = load(scenario, simulate_trolley=True)
        return [run(scenario, scenario, mode, PolicyConfig(), (data, requests), output=self.input)
                for mode in ("fixed_order", "adaptive")]

    def test_one_aborted_run_does_not_stop_the_summary(self):
        self.mock_pair("s1")
        fixed, adaptive = self.mock_pair("s4")
        manifest_path = adaptive.with_name("manifest.json")
        manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
        manifest_path.write_text(json.dumps(dict(manifest, stop_reason="aborted")), encoding="utf-8")
        code, out, err = run_main(self.input, self.output)
        self.assertEqual(code, 0)
        self.assertIn("Valid runs: 3, excluded: 1,", out)
        self.assertIn(f"Excluded {adaptive.parent}: Incomplete run: aborted", err)
        self.assertIn("Pair s4 left out of paired differences", err)
        self.assertEqual(read_csv(self.output / "excluded_runs.csv"), [dict(
            folder=adaptive.parent.name, pair_id="s4", scenario="s4", policy="adaptive",
            reason="Incomplete run: aborted")])
        # The other leg stays in the summary and the aggregate.
        summary = read_csv(self.output / "summary.csv")
        self.assertEqual(sorted((r["scenario"], r["policy"]) for r in summary),
                         [("s1", "adaptive"), ("s1", "fixed_order"), ("s4", "fixed_order")])
        self.assertEqual(list(summary[0]), SUMMARY_COLUMNS)
        self.assertIn(("s4", "fixed_order"), {(r["scenario"], r["policy"])
                                              for r in read_csv(self.output / "aggregate.csv")})
        # ...but not in the paired differences.
        differences = read_csv(self.output / "paired_differences.csv")
        self.assertEqual({r["scenario"] for r in differences}, {"s1"})
        self.assertEqual([r["row_type"] for r in differences], ["pair"] + SUMMARY_ROWS)

    def test_gazebo_pair_with_different_code_is_left_out_of_paired_differences(self):
        delivered = deliveries((10, "r1", "DELIVERED"))
        gazebo = dict(world="care_home", requests=[], seed=1, detector={}, tool_versions={},
                      git_revision="abc", git_dirty=False, rendering="egl", robot="carehome_delivery_robot",
                      doorway_look_first=False, trolley_clear_after_s=None)
        for pair_id, adaptive_revision in (("same", "abc"), ("changed", "def")):
            write_run(self.input, delivered, pair_id=pair_id, policy="fixed_order", **gazebo)
            write_run(self.input, delivered, pair_id=pair_id, policy="adaptive",
                      **dict(gazebo, git_revision=adaptive_revision))
        code, out, err = run_main(self.input, self.output)
        self.assertEqual(code, 0)
        self.assertIn("Pair changed left out of paired differences: its runs have different git_revision", err)
        differences = read_csv(self.output / "paired_differences.csv")
        self.assertEqual([(r["row_type"], r["pair_id"]) for r in differences],
                         [("pair", "same")] + [(name, "") for name in SUMMARY_ROWS])
        # Both runs of the rejected pair are still real runs in summary.csv.
        self.assertEqual(len(read_csv(self.output / "summary.csv")), 4)
        # The adaptive aggregate row mixes two code versions, so metrics says so.
        self.assertIn("aggregate.csv row scenario=s1, policy=adaptive, backend=gazebo_nav2, "
                      "robot=carehome_delivery_robot, doorway_look_first=False mixes runs from "
                      "code versions abc, def", err)
        self.assertNotIn("policy=fixed_order, backend=gazebo_nav2, robot=carehome_delivery_robot, "
                         "doorway_look_first=False mixes", err)

    def test_unreadable_runs_are_excluded_with_a_reason(self):
        self.mock_pair("s1")
        delivered = deliveries((10, "r1", "DELIVERED"), (20, "r2", "DELIVERED"), (30, "r3", "DELIVERED"))
        events = write_run(self.input, delivered, pair_id="cut", policy="adaptive")
        events.write_text(events.read_text(encoding="utf-8")[:-20], encoding="utf-8")  # Cut off mid-line.
        broken = write_run(self.input, delivered, pair_id="broken", policy="fixed_order")
        broken.with_name("manifest.json").write_text("{\"pair_id\": ", encoding="utf-8")
        missing = write_run(self.input, delivered, pair_id="missing", policy="adaptive")
        missing.unlink()
        no_field = write_run(self.input, delivered, pair_id="old", policy="adaptive", limit_seconds=900)
        manifest = json.loads(no_field.with_name("manifest.json").read_text(encoding="utf-8"))
        del manifest["started_at"]
        no_field.with_name("manifest.json").write_text(json.dumps(manifest), encoding="utf-8")
        running = write_run(self.input, delivered, pair_id="live", policy="adaptive", stop_reason="running")
        code, out, err = run_main(self.input, self.output)
        self.assertEqual(code, 0)
        reasons = {row["pair_id"]: row for row in read_csv(self.output / "excluded_runs.csv")}
        self.assertEqual(set(reasons), {"cut", "broken", "missing", "old", "live"})
        self.assertIn("unreadable event on line", reasons["cut"]["reason"])
        self.assertTrue(reasons["broken"]["reason"].startswith("unreadable manifest.json:"))
        # Without a manifest the pair and policy come from the folder names.
        self.assertEqual((reasons["broken"]["policy"], reasons["broken"]["folder"]),
                         ("fixed_order", broken.parent.name))
        self.assertEqual(reasons["missing"]["reason"], "cannot read events.jsonl: No such file or directory")
        self.assertEqual(reasons["old"]["reason"], "missing field 'started_at'")
        self.assertEqual(reasons["live"]["reason"], "Incomplete run: running")
        self.assertEqual(reasons["live"]["scenario"], "s1")
        for run_events in (events, broken, missing, no_field, running):
            self.assertIn(f"Excluded {run_events.parent}:", err)
        self.assertEqual(len(read_csv(self.output / "summary.csv")), 2)

    def test_fails_only_when_no_valid_run_is_left(self):
        self.mock_pair("s1")
        for path in self.input.rglob("manifest.json"):
            path.write_text(json.dumps(dict(json.loads(path.read_text(encoding="utf-8")),
                                            stop_reason="aborted")), encoding="utf-8")
        code, _, err = run_main(self.input, self.output)
        self.assertEqual(code, 1)
        self.assertIn("No valid paired runs", err)
        self.assertEqual(len(read_csv(self.output / "excluded_runs.csv")), 2)
        self.assertFalse((self.output / "summary.csv").exists())

    def test_a_clean_run_rewrites_an_old_exclusion_list(self):
        self.mock_pair("s1")
        self.output.mkdir()
        (self.output / "excluded_runs.csv").write_text("folder,pair_id,scenario,policy,reason\nold,x,s1,adaptive,stale\n",
                                                       encoding="utf-8")
        code, out, _ = run_main(self.input, self.output)
        self.assertEqual(code, 0)
        self.assertIn("complete pairs: 1 ->", out)
        self.assertEqual(read_csv(self.output / "excluded_runs.csv"), [])

    def test_older_gazebo_manifests_without_the_newer_fields(self):
        # Older runs recorded no robot, world, seed, people or Room 2 removal outcome.
        steps = deliveries((100, "r1", "DELIVERED"), (200, "r2", "DELIVERED"), (300, "r3", "DELIVERED"))
        slower = deliveries((150, "r1", "DELIVERED"), (260, "r2", "DELIVERED"), (390, "r3", "FAILED"))
        for pair_id, fixed, adaptive in (("old1", steps, slower), ("old2", slower, steps)):
            write_run(self.input, fixed, pair_id=pair_id, policy="fixed_order", scenario="s3")
            write_run(self.input, adaptive, pair_id=pair_id, policy="adaptive", scenario="s3")
        # A newer S2 pair records the people and the robot.
        people = {"closest_centre_m": 0.9, "closest_clearance_m": 0.3, "waits": 2}
        for policy, distance in (("fixed_order", 0.9), ("adaptive", 1.2)):
            write_run(self.input, steps, pair_id="new", policy=policy, scenario="s2", world="care_home_people",
                      robot="carehome_delivery_robot", doorway_look_first=False, seed=1,
                      people=dict(people, closest_centre_m=distance))
        code, _, err = run_main(self.input, self.output)
        self.assertEqual((code, err), (0, ""))
        summary = {(r["pair_id"], r["policy"]): r for r in read_csv(self.output / "summary.csv")}
        old = summary[("old1", "adaptive")]
        self.assertEqual((old["robot"], old["seed"], old["s3_room_2_after_removal"],
                          old["closest_person_centre_m"]), ("", "", "", ""))
        self.assertEqual((old["last_delivery_seconds"], old["all_terminal_seconds"]), ("260", "390"))
        aggregate_rows = {(r["scenario"], r["policy"]): r for r in read_csv(self.output / "aggregate.csv")}
        self.assertEqual(aggregate_rows[("s3", "adaptive")]["n"], "2")
        self.assertEqual(aggregate_rows[("s3", "adaptive")]["delivery_completion_seconds_n"], "1")
        self.assertEqual(aggregate_rows[("s2", "adaptive")]["closest_person_centre_m_mean"], "1.2")
        differences = read_csv(self.output / "paired_differences.csv")
        s2_mean = next(r for r in differences if r["scenario"] == "s2" and r["row_type"] == "mean")
        self.assertAlmostEqual(float(s2_mean["closest_person_centre_m_difference"]), 0.3)
        s3_mean = next(r for r in differences if r["scenario"] == "s3" and r["row_type"] == "mean")
        self.assertEqual(float(s3_mean["last_delivery_seconds_difference"]), 0)  # (-40 + 40) / 2
        s3_sd = next(r for r in differences if r["scenario"] == "s3" and r["row_type"] == "sd")
        self.assertAlmostEqual(float(s3_sd["last_delivery_seconds_difference"]), stdev([-40, 40]))

    def test_mock_pairs_show_the_new_columns(self):
        self.mock_pair("s1")
        self.mock_pair("s4")
        code, _, err = run_main(self.input, self.output)
        self.assertEqual((code, err), (0, ""))
        self.assertEqual(list(read_csv(self.output / "requests.csv")[0]), REQUEST_COLUMNS)
        summary = {(r["scenario"], r["policy"]): r for r in read_csv(self.output / "summary.csv")}
        adaptive, fixed = summary[("s4", "adaptive")], summary[("s4", "fixed_order")]
        # The mock detector reports Room 2 blocked; every postponement is the detector's.
        self.assertNotEqual(adaptive["postponements"], "0")
        self.assertEqual(adaptive["postponed_detector"], adaptive["postponements"])
        self.assertGreater(int(adaptive["detector_blocked_reports"]), 0)
        self.assertEqual((adaptive["detector_false_alarms"], adaptive["first_blockage_seconds"]), ("0", "1"))
        # Fixed order ignores the detector, so its reports are not recorded.
        self.assertEqual((fixed["detector_blocked_reports"], fixed["detector_false_alarms"],
                          fixed["first_blockage_seconds"]), ("", "", ""))
        # Mock runs have no arrival checks and no extra launch arguments.
        for row in summary.values():
            self.assertEqual((row["arrivals_checked"], row["delivered_inside_room"],
                              row["mean_arrival_error_m"], row["variant"]), ("0", "", "", ""))
        aggregate_rows = read_csv(self.output / "aggregate.csv")
        self.assertEqual(list(aggregate_rows[0])[-1], "variant")
        s4 = next(r for r in aggregate_rows if r["scenario"] == "s4" and r["policy"] == "adaptive")
        self.assertEqual((s4["postponements_n"], s4["mean_arrival_error_m_n"]), ("1", "0"))
        differences = read_csv(self.output / "paired_differences.csv")
        counts = {r["row_type"]: r for r in differences if r["scenario"] == "s4" and r["row_type"] != "pair"}
        self.assertEqual(list(counts), SUMMARY_ROWS)
        # Adaptive postponed and fixed order did not: one pair with adaptive higher.
        self.assertEqual([counts[name]["postponements_difference"] for name in SUMMARY_ROWS[3:]], ["0", "0", "1"])


class ArrivalCheckTests(unittest.TestCase):
    """Manifest "arrivals" (ground-truth stop of each delivery) in requests.csv and summary.csv."""

    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.root = Path(self.directory.name)

    def tearDown(self):
        self.directory.cleanup()

    def calculate(self, events, **manifest):
        return calculate(write_run(self.root, events, pair_id=f"run{len(list(self.root.iterdir()))}",
                                   **manifest))

    def test_columns_are_empty_without_arrival_checks(self):
        # Older Gazebo runs and mock runs have no "arrivals" in the manifest.
        summary, rows = self.calculate(deliveries((10, "r1", "DELIVERED"), (20, "r2", "DELIVERED")))
        self.assertEqual((summary["arrivals_checked"], summary["delivered_inside_room"],
                          summary["mean_arrival_error_m"], summary["max_arrival_error_m"]), (0, None, None, None))
        self.assertEqual({(row["arrival_error_m"], row["inside_room"]) for row in rows}, {(None, None)})
        self.assertEqual(list(rows[0])[-2:], ["arrival_error_m", "inside_room"])

    def test_checked_deliveries(self):
        events = deliveries((10, "r1", "DELIVERED"), (20, "r2", "DELIVERED"), (30, "r3", "FAILED"))
        arrivals = {"r1": arrival("room_2", 10, 0.12, True), "r2": arrival("room_1", 20, 0.45, False),
                    # Not delivered, so not a delivery to check even if an entry is there.
                    "r3": arrival("room_3", 30, 2.0, False)}
        summary, rows = self.calculate(events, arrivals=arrivals)
        self.assertEqual((summary["arrivals_checked"], summary["delivered_inside_room"]), (2, 1))
        self.assertAlmostEqual(summary["mean_arrival_error_m"], 0.285)
        self.assertEqual(summary["max_arrival_error_m"], 0.45)
        by_request = {row["request_id"]: (row["arrival_error_m"], row["inside_room"]) for row in rows}
        self.assertEqual(by_request, {"r1": (0.12, True), "r2": (0.45, False), "r3": (None, None)})

    def test_unknown_room_bounds_count_the_error_but_not_inside_room(self):
        # The runner writes inside_room null when it has no bounds for the room.
        events = deliveries((10, "r1", "DELIVERED"), (20, "r2", "DELIVERED"))
        arrivals = {"r1": dict(arrival("room_2", 10, 0.1, True), inside_room=None),
                    "r2": arrival("room_1", 20, 0.3, True)}
        summary, rows = self.calculate(events, arrivals=arrivals)
        self.assertEqual((summary["arrivals_checked"], summary["delivered_inside_room"]), (2, 1))
        self.assertAlmostEqual(summary["mean_arrival_error_m"], 0.2)
        self.assertEqual({row["request_id"]: row["inside_room"] for row in rows},
                         {"r1": None, "r2": True, "r3": None})  # r3 was not delivered
        only_unknown = {"r1": dict(arrival("room_2", 10, 0.1, True), inside_room=None)}
        summary, _ = self.calculate(deliveries((10, "r1", "DELIVERED")), arrivals=only_unknown)
        self.assertEqual((summary["arrivals_checked"], summary["delivered_inside_room"]), (1, None))

    def test_a_delivery_without_an_entry_is_not_checked(self):
        events = deliveries((10, "r1", "DELIVERED"), (20, "r2", "DELIVERED"), (30, "r3", "DELIVERED"))
        summary, rows = self.calculate(events, arrivals={"r2": arrival("room_1", 20, 0.3, False)})
        self.assertEqual((summary["arrivals_checked"], summary["delivered_inside_room"],
                          summary["mean_arrival_error_m"], summary["max_arrival_error_m"]), (1, 0, 0.3, 0.3))
        self.assertEqual(sum(row["arrival_error_m"] is None for row in rows), 2)

    def test_nothing_checked_when_nothing_was_delivered(self):
        # S6: every request failed, so the runner recorded no arrival.
        events = deliveries((10, "r1", "FAILED"), (20, "r2", "FAILED"), (30, "r3", "FAILED"))
        for arrivals in ({}, None):
            with self.subTest(arrivals=arrivals):
                summary, _ = self.calculate(events, arrivals=arrivals)
                self.assertEqual((summary["arrivals_checked"], summary["delivered_inside_room"],
                                  summary["mean_arrival_error_m"]), (0, None, None))

    def test_malformed_arrival_checks_are_rejected(self):
        events = deliveries((10, "r1", "DELIVERED"))
        good = arrival("room_2", 10, 0.1, True)
        cases = {"not an object": ["r1"], "entry not an object": {"r1": "inside"},
                 "no error": {"r1": {k: v for k, v in good.items() if k != "error_m"}},
                 "error as text": {"r1": dict(good, error_m="0.1")},
                 "error as a boolean": {"r1": dict(good, error_m=True)},
                 "negative error": {"r1": dict(good, error_m=-0.1)},
                 "no inside_room": {"r1": {k: v for k, v in good.items() if k != "inside_room"}},
                 "inside_room as a number": {"r1": dict(good, inside_room=1)},
                 "inside_room as text": {"r1": dict(good, inside_room="true")}}
        for name, arrivals in cases.items():
            with self.subTest(name), self.assertRaisesRegex(ValueError, "arrival"):
                self.calculate(events, arrivals=arrivals)
        # JSON has no NaN or infinity, but Python's json module reads them.
        for value in ("NaN", "Infinity"):
            path = write_run(self.root, events, pair_id=value, arrivals={"r1": good})
            manifest = path.with_name("manifest.json")
            manifest.write_text(manifest.read_text().replace('"error_m": 0.1', f'"error_m": {value}'))
            with self.subTest(value), self.assertRaisesRegex(ValueError, "malformed arrival check for request r1"):
                calculate(path)

    def test_command_line_writes_arrival_columns_and_leaves_out_a_malformed_run(self):
        events = deliveries((10, "r1", "DELIVERED"), (20, "r2", "DELIVERED"), (30, "r3", "DELIVERED"))
        checked = {"r1": arrival("room_2", 10, 0.12, True), "r2": arrival("room_1", 20, 0.5, False)}
        inputs = self.root / "outputs"
        write_run(inputs, events, pair_id="good", policy="fixed_order", arrivals=checked)
        write_run(inputs, events, pair_id="good", policy="adaptive",
                  arrivals=dict(checked, r2=arrival("room_1", 20, 0.25, True)))
        write_run(inputs, events, pair_id="bad", policy="adaptive", arrivals={"r1": dict(checked["r1"], error_m=None)})
        code, _, err = run_main(inputs, self.root / "results")
        self.assertEqual(code, 0)
        self.assertIn("malformed arrival check for request r1", err)
        requests = read_csv(self.root / "results/requests.csv")
        self.assertEqual(list(requests[0]), REQUEST_COLUMNS)
        fixed = {r["request_id"]: (r["arrival_error_m"], r["inside_room"])
                 for r in requests if r["policy"] == "fixed_order"}
        self.assertEqual(fixed, {"r1": ("0.12", "True"), "r2": ("0.5", "False"), "r3": ("", "")})
        summary = {r["policy"]: r for r in read_csv(self.root / "results/summary.csv")}
        self.assertEqual((summary["fixed_order"]["arrivals_checked"], summary["fixed_order"]["delivered_inside_room"],
                          summary["fixed_order"]["max_arrival_error_m"]), ("2", "1", "0.5"))
        mean_row = next(r for r in read_csv(self.root / "results/paired_differences.csv") if r["row_type"] == "mean")
        self.assertAlmostEqual(float(mean_row["mean_arrival_error_m_difference"]), 0.185 - 0.31)


class PostponementCauseTests(unittest.TestCase):
    """Why each postponement happened, and what the blockage detector reported."""

    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.root = Path(self.directory.name)

    def tearDown(self):
        self.directory.cleanup()

    def summary(self, events, **manifest):
        path = write_run(self.root, events, pair_id=f"run{len(list(self.root.iterdir()))}", **manifest)
        return calculate(path)[0]

    def causes(self, summary):
        return {column: summary[column] for column in metrics.POSTPONEMENT_COLUMNS}

    def test_persistent_blockage_in_s4(self):
        summary = self.summary(s4_adaptive(), scenario="s4", world="care_home_blocked", ready_at=16)
        self.assertEqual(summary["postponements"], 2)
        self.assertEqual(self.causes(summary), dict(postponed_detector=2, postponed_no_path=0, postponed_timeout=0,
                                                    postponed_nav2_timeout=0, postponed_other=0))
        # BLOCKED reports at 94, 95, 117, 118, 249 and 356 s; PROGRESS and UNKNOWN do not count.
        self.assertEqual(summary["detector_blocked_reports"], 6)
        self.assertEqual(summary["first_blockage_seconds"], 94 - 16)
        # Room 2 really is blocked in this world.
        self.assertEqual(summary["detector_false_alarms"], 0)

    def test_every_report_is_a_false_alarm_in_a_clear_world(self):
        # Modelled on Gazebo S2 adaptive (pair 9400cc...): people near Room 3 look like a blockage.
        events = deliveries((50, "r1", "DELIVERED"), (100, "r2", "DELIVERED"))
        events += submitted(100, "r3") + observed(160, "r3", "BLOCKED") + observed(161, "r3", "BLOCKED")
        events += observed(162, "r3", "BLOCKED") + cancelled_for(181, "r3", "persistent_blockage")
        events += postponed(181, "r3", "persistent_blockage", priority=1)
        events += submitted(201, "r3") + observed(202, "r3", "PROGRESS") + became(300, "r3", "DELIVERED")
        for world in ("care_home_people", "care_home"):
            with self.subTest(world=world):
                summary = self.summary(events, scenario="s2", world=world)
                self.assertEqual((summary["detector_blocked_reports"], summary["detector_false_alarms"],
                                  summary["postponed_detector"], summary["first_blockage_seconds"]), (3, 3, 1, 160))

    def test_false_alarms_depend_on_the_room(self):
        # In the S3/S4 world only Room 2 is blocked; a report on the way to Room 1 is a false alarm.
        events = deliveries()
        events += submitted(5, "r1") + observed(40, "r1", "BLOCKED") + observed(41, "r1", "BLOCKED")
        events += cancelled_for(60, "r1", "persistent_blockage") + postponed(60, "r1", "persistent_blockage")
        events += submitted(61, "r2") + observed(70, "r2", "BLOCKED") + became(110, "r2", "DELIVERED")
        cases = {"care_home_blocked": 1, "care_home_all_blocked": 0, "care_home_people": 3, None: None,
                 "legacy_mock": None}
        for world, false_alarms in cases.items():
            with self.subTest(world=world):
                summary = self.summary(events, world=world)
                self.assertEqual(summary["detector_blocked_reports"], 3)
                self.assertEqual(summary["detector_false_alarms"], false_alarms)

    def test_no_path_postponements_and_first_blockage_before_any_report(self):
        # Modelled on Gazebo S6 adaptive (pair 25276b...): Nav2 finds no path, then the detector reports.
        events = deliveries() + submitted(5, "r1")
        events += [(30, "navigation_result", "r1", {"outcome": "FAILED", "reason": "", "failure": "NO_PATH"})]
        events += postponed(30, "r1", "NO_PATH") + submitted(31, "r2") + observed(70, "r2", "BLOCKED")
        events += cancelled_for(90, "r2", "persistent_blockage") + postponed(90, "r2", "persistent_blockage", 2)
        events += submitted(91, "r3") + [(92, "navigation_result", "r3", {"outcome": "FAILED", "failure": "NO_PATH"})]
        events += postponed(92, "r3", "NO_PATH", 1)
        summary = self.summary(events, scenario="s6", world="care_home_all_blocked", ready_at=4)
        self.assertEqual(self.causes(summary), dict(postponed_detector=1, postponed_no_path=2, postponed_timeout=0,
                                                    postponed_nav2_timeout=0, postponed_other=0))
        self.assertEqual(summary["first_blockage_seconds"], 26)  # the first postponement, at 30 s
        self.assertEqual((summary["detector_blocked_reports"], summary["detector_false_alarms"]), (1, 0))

    def test_every_reason_has_one_column_and_they_add_up(self):
        events = deliveries()
        reasons = ["persistent_blockage", "NO_PATH", "attempt_timeout", "NAVIGATION_TIMEOUT", "readiness_revoked",
                   "path_unavailable", "BLOCKED", None]
        for t, reason in enumerate(reasons, start=10):
            events += postponed(t, "r1", reason)
        summary = self.summary(events)
        self.assertEqual(self.causes(summary), dict(postponed_detector=1, postponed_no_path=1, postponed_timeout=1,
                                                    postponed_nav2_timeout=1, postponed_other=4))
        self.assertEqual(sum(self.causes(summary).values()), summary["postponements"])
        # A postponement with no detector report still sets the first blockage time.
        self.assertEqual((summary["first_blockage_seconds"], summary["detector_blocked_reports"]), (10, 0))

    def test_only_events_up_to_the_cutoff_count(self):
        events = deliveries() + submitted(5, "r1") + observed(80, "r1", "BLOCKED")
        events += cancelled_for(100, "r1", "persistent_blockage") + postponed(100, "r1", "persistent_blockage")
        # After the cutoff (stopped_at 100): not counted.
        events += submitted(101, "r2") + observed(110, "r2", "BLOCKED") + postponed(130, "r2", "NO_PATH")
        summary = self.summary(events, stopped_at=100, stop_reason="run_limit", world="care_home")
        self.assertEqual((summary["postponements"], summary["postponed_detector"], summary["postponed_no_path"]),
                         (1, 1, 0))
        self.assertEqual((summary["detector_blocked_reports"], summary["detector_false_alarms"]), (1, 1))
        # Cut off before any report or postponement: nothing to time.
        early = self.summary(events, stopped_at=50, stop_reason="run_limit", world="care_home")
        self.assertEqual((early["first_blockage_seconds"], early["detector_blocked_reports"], early["postponements"]),
                         (None, 0, 0))

    def test_fixed_order_does_not_record_detector_reports(self):
        # Modelled on Gazebo S4 fixed_order: the adapter logs every report as ignored, without its status.
        events = deliveries() + submitted(19, "r1") + ignored(20) + ignored(94)
        events += cancelled_for(199, "r1", "attempt_timeout") + became(199, "r1", "PENDING")
        events += submitted(219, "r1") + ignored(220) + became(400, "r1", "DELIVERED")
        summary = self.summary(events, policy="fixed_order", world="care_home_blocked")
        self.assertEqual((summary["postponements"], summary["cancellations"]), (0, 1))
        self.assertEqual(set(self.causes(summary).values()), {0})
        self.assertEqual((summary["first_blockage_seconds"], summary["detector_blocked_reports"],
                          summary["detector_false_alarms"]), (None, None, None))

    def test_no_first_blockage_time_without_readiness(self):
        events = deliveries() + submitted(5, "r1") + observed(40, "r1", "BLOCKED")
        summary = self.summary(events, ready_at=None)
        self.assertEqual((summary["first_blockage_seconds"], summary["detector_blocked_reports"]), (None, 1))

    def test_causes_on_real_mock_runs(self):
        for scenario in ("s3", "s4", "s6"):
            with self.subTest(scenario=scenario):
                data, requests = load(scenario, simulate_trolley=True)
                path = run(scenario, scenario, "adaptive", PolicyConfig(), (data, requests), output=self.root)
                summary, _ = calculate(path)
                self.assertGreater(summary["postponements"], 0)
                self.assertEqual(summary["postponed_detector"], summary["postponements"])
                self.assertGreater(summary["detector_blocked_reports"], 0)
                self.assertEqual(summary["detector_false_alarms"], 0)


class ComparedMetricTests(unittest.TestCase):
    """The compared metrics and the adaptive_lower, equal and adaptive_higher rows."""
    summary = staticmethod(fake_summary)

    def test_new_metrics_reach_aggregate_and_paired_differences(self):
        added = ("all_terminal_seconds", "urgent_success_rate", "postponements", "goals_submitted",
                 "cancellations", "staff_alerts", "mean_arrival_error_m")
        self.assertEqual(metrics.COMPARED[-len(added):], added)
        [row] = aggregate([self.summary(postponements=2, staff_alerts=1),
                           self.summary(postponements=4, staff_alerts=1)])
        self.assertEqual((row["postponements_n"], row["postponements_mean"], row["staff_alerts_sd"]), (2, 3, 0))
        rows, _ = paired_differences([self.summary("fixed_order", goals_submitted=5, urgent_success_rate=0.0),
                                      self.summary("adaptive", goals_submitted=3, urgent_success_rate=1.0)])
        self.assertEqual((rows[0]["goals_submitted_difference"], rows[0]["urgent_success_rate_difference"]), (-2, 1))

    def test_urgent_success_rate(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            cases = ((deliveries((10, "r1", "DELIVERED")), 1.0), (deliveries((10, "r1", "FAILED")), 0.0))
            for number, (events, rate) in enumerate(cases):
                summary = calculate(write_run(root, events, pair_id=str(number)))[0]
                self.assertEqual(summary["urgent_success_rate"], rate)
            # No urgent (priority 3) request at all: empty.
            events = [(0, "run_started", None, {}), (0, "ownership_changed", None, {"ready": True})]
            events += accepted(0, "r2", "room_1", 2) + submitted(5, "r2") + became(10, "r2", "DELIVERED")
            self.assertIsNone(calculate(write_run(root, events, pair_id="calm"))[0]["urgent_success_rate"])

    def test_pairs_are_counted_by_how_adaptive_compares(self):
        values = {"lower": (3, 1), "equal": (1, 1), "higher": (0, 2), "also-equal": (2 / 3, 2 / 3),
                  "no-fixed": (None, 2), "no-adaptive": (2, None)}  # (fixed_order, adaptive)
        runs = []
        for pair_id, (fixed, adaptive) in values.items():
            runs += [self.summary("fixed_order", pair_id=pair_id, postponements=fixed, success_rate=1.0),
                     self.summary("adaptive", pair_id=pair_id, postponements=adaptive, success_rate=1.0)]
        rows, _ = paired_differences(runs)
        self.assertEqual([r["row_type"] for r in rows], ["pair"] * len(values) + SUMMARY_ROWS)
        counts = {r["row_type"]: r for r in rows if r["row_type"] != "pair"}
        self.assertEqual([counts[name]["postponements_difference"] for name in SUMMARY_ROWS[2:]], [4, 1, 2, 1])
        self.assertEqual([counts[name]["success_rate_difference"] for name in SUMMARY_ROWS[2:]], [6, 0, 6, 0])
        # A metric no pair has: every count is zero.
        self.assertEqual([counts[name]["closest_person_centre_m_difference"] for name in SUMMARY_ROWS[2:]],
                         [0, 0, 0, 0])
        for metric in metrics.COMPARED:
            self.assertEqual(sum(counts[name][metric + "_difference"] for name in SUMMARY_ROWS[3:]),
                             counts["n"][metric + "_difference"], metric)
        self.assertEqual({counts[name]["pair_id"] for name in SUMMARY_ROWS}, {""})

    def test_each_setting_gets_its_own_count_rows(self):
        runs = [self.summary("fixed_order", pair_id="look", staff_alerts=1),
                self.summary("adaptive", pair_id="look", staff_alerts=0),
                self.summary("fixed_order", pair_id="no-look", look_first=False, staff_alerts=1),
                self.summary("adaptive", pair_id="no-look", look_first=False, staff_alerts=3)]
        rows, _ = paired_differences(runs)
        def counts(row_type):
            return {r["doorway_look_first"]: r["staff_alerts_difference"] for r in rows if r["row_type"] == row_type}

        self.assertEqual((counts("adaptive_lower"), counts("adaptive_higher")),
                         ({False: 0, True: 1}, {False: 1, True: 0}))


class VariantTests(unittest.TestCase):
    """Runs with different extra launch arguments (manifest launch_args) are different settings."""
    summary = staticmethod(fake_summary)
    TUNED = "attempt_timeout_s:=60"
    GAZEBO = dict(world="care_home", requests=[], seed=1, detector={}, tool_versions={}, git_revision="abc",
                  git_dirty=False, rendering="egl", robot="carehome_delivery_robot", doorway_look_first=False,
                  trolley_clear_after_s=None)

    def test_variant_text(self):
        self.assertEqual(metrics.variant({}), "")
        self.assertEqual(metrics.variant({"launch_args": {}}), "")
        self.assertEqual(metrics.variant({"launch_args": None}), "")
        self.assertEqual(metrics.variant({"launch_args": {"attempt_timeout_s": "60"}}), self.TUNED)
        self.assertEqual(metrics.variant({"launch_args": {"retry_cooldown_s": "10", "attempt_timeout_s": "60"}}),
                         "attempt_timeout_s:=60 retry_cooldown_s:=10")
        with self.assertRaisesRegex(ValueError, "launch_args"):
            metrics.variant({"launch_args": ["attempt_timeout_s:=60"]})

    def test_summary_has_the_variant_last(self):
        with tempfile.TemporaryDirectory() as directory:
            events = deliveries((10, "r1", "DELIVERED"))
            path = write_run(Path(directory), events, launch_args={"attempt_timeout_s": "60"})
            summary = calculate(path)[0]
            self.assertEqual((list(summary)[-1], summary["variant"]), ("variant", self.TUNED))

    def test_the_pair_check_compares_launch_args(self):
        manifest = dict(self.GAZEBO, pair_id="p", scenario="s1", policy={"mode": "adaptive"}, started_at=0,
                        ready_at=10, limit_seconds=910)
        self.assertEqual(metrics.pair_settings(manifest)["launch_args"], {})
        self.assertEqual(metrics.pair_settings(dict(manifest, launch_args={"a": "1"}))["launch_args"], {"a": "1"})
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            cases = (({}, {}, None), ({"launch_args": {}}, {}, None),
                     ({"launch_args": {"attempt_timeout_s": "60"}}, {"launch_args": {"attempt_timeout_s": "60"}}, None),
                     ({"launch_args": {"attempt_timeout_s": "60"}}, {}, "different launch_args"),
                     ({"launch_args": {"attempt_timeout_s": "60"}}, {"launch_args": {"attempt_timeout_s": "90"}},
                      "different launch_args"))
            for number, (fixed_extra, adaptive_extra, error) in enumerate(cases):
                pair = root / str(number)
                for mode, extra in (("fixed_order", fixed_extra), ("adaptive", adaptive_extra)):
                    leg = dict(manifest, policy={"mode": mode, "enforce_adaptive_attempt_timeout": True}, **extra)
                    path = pair / mode / "run-1/manifest.json"
                    path.parent.mkdir(parents=True)
                    path.write_text(json.dumps(leg), encoding="utf-8")
                with self.subTest(fixed=fixed_extra, adaptive=adaptive_extra):
                    if error is None:
                        verify_pair(pair)
                    else:
                        with self.assertRaisesRegex(RuntimeError, error):
                            verify_pair(pair)

    def test_variants_are_kept_apart(self):
        runs = [self.summary("fixed_order", pair_id="plain", success_rate=0.0),
                self.summary("adaptive", pair_id="plain", success_rate=1.0),
                self.summary("fixed_order", pair_id="tuned", variant=self.TUNED, success_rate=1.0),
                self.summary("adaptive", pair_id="tuned", variant=self.TUNED, success_rate=1.0),
                self.summary("fixed_order", pair_id="mixed"),
                self.summary("adaptive", pair_id="mixed", variant=self.TUNED)]
        groups = aggregate(runs)
        self.assertEqual(sorted((row["policy"], row["variant"], row["n"]) for row in groups),
                         [("adaptive", "", 1), ("adaptive", self.TUNED, 2),
                          ("fixed_order", "", 2), ("fixed_order", self.TUNED, 1)])
        self.assertEqual({list(row)[-1] for row in groups}, {"variant"})
        self.assertEqual(list(groups[0])[:6], ["scenario", "policy", "backend", "robot", "doorway_look_first", "n"])
        rows, notes = paired_differences(runs)
        self.assertEqual(notes, ["Pair mixed left out of paired differences: its runs have different variant"])
        means = {r["variant"]: r["success_rate_difference"] for r in rows if r["row_type"] == "mean"}
        self.assertEqual(means, {"": 1, self.TUNED: 0})
        self.assertEqual({list(row)[-1] for row in rows}, {"variant"})

    def test_mixed_code_note_names_a_variant_only_when_there_is_one(self):
        runs, settings = [], {}
        for variant_text in ("", self.TUNED):
            for revision in ("abc", "def"):
                run_id = f"{variant_text}-{revision}"
                runs.append(self.summary(run_id=run_id, variant=variant_text))
                settings[run_id] = dict(git_revision=revision, git_dirty=False)
        notes = metrics.mixed_code_notes(runs, settings)
        self.assertEqual(notes, [
            "aggregate.csv row scenario=s3, policy=adaptive, backend=gazebo_nav2, robot=carehome_delivery_robot, "
            "doorway_look_first=True mixes runs from code versions abc, def; run metrics on one version's outputs",
            "aggregate.csv row scenario=s3, policy=adaptive, backend=gazebo_nav2, robot=carehome_delivery_robot, "
            f"doorway_look_first=True, variant={self.TUNED} mixes runs from code versions abc, def; "
            "run metrics on one version's outputs"])

    def test_command_line_writes_the_variant_last(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            events = deliveries((10, "r1", "DELIVERED"), (20, "r2", "DELIVERED"), (30, "r3", "DELIVERED"))
            slower = deliveries((15, "r1", "DELIVERED"), (25, "r2", "DELIVERED"), (40, "r3", "DELIVERED"))
            tuned = {"attempt_timeout_s": "60"}
            for pair_id, extra in (("plain", {}), ("tuned", {"launch_args": tuned})):
                write_run(root / "outputs", events, pair_id=pair_id, policy="fixed_order", **self.GAZEBO, **extra)
                write_run(root / "outputs", slower, pair_id=pair_id, policy="adaptive", **self.GAZEBO, **extra)
            # An older pair without launch_args also passes the pair check.
            write_run(root / "outputs", events, pair_id="old", policy="fixed_order", **self.GAZEBO)
            write_run(root / "outputs", slower, pair_id="old", policy="adaptive", **self.GAZEBO)
            code, out, err = run_main(root / "outputs", root / "results")
            self.assertEqual((code, err), (0, ""))
            self.assertIn("complete pairs: 3 ->", out)
            summary = read_csv(root / "results/summary.csv")
            self.assertEqual(list(summary[0]), SUMMARY_COLUMNS)
            self.assertEqual({r["pair_id"]: r["variant"] for r in summary},
                             {"plain": "", "old": "", "tuned": self.TUNED})
            groups = read_csv(root / "results/aggregate.csv")
            self.assertEqual(sorted((r["policy"], r["variant"], r["n"]) for r in groups),
                             [("adaptive", "", "2"), ("adaptive", self.TUNED, "1"),
                              ("fixed_order", "", "2"), ("fixed_order", self.TUNED, "1")])
            self.assertEqual(list(groups[0])[-1], "variant")
            differences = read_csv(root / "results/paired_differences.csv")
            self.assertEqual(list(differences[0])[:6], ["row_type", "scenario", "backend", "robot",
                                                        "doorway_look_first", "pair_id"])
            self.assertEqual(list(differences[0])[-1], "variant")
            self.assertEqual([(r["row_type"], r["variant"]) for r in differences],
                             [("pair", "")] * 2 + [(name, "") for name in SUMMARY_ROWS]
                             + [("pair", self.TUNED)] + [(name, self.TUNED) for name in SUMMARY_ROWS])


if __name__ == "__main__":
    unittest.main()
