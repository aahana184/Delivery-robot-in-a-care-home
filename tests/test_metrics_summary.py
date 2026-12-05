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
        self.assertEqual(list(summary), OLD_COLUMNS + NEW_COLUMNS)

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
                 backend="gazebo_nav2", pair_id="p", **values):
    """A summary.csv row with only the fields aggregation uses; metrics default to empty."""
    row = dict(pair_id=pair_id, scenario="s3", policy=policy, backend=backend, world="care_home_blocked",
               robot=robot, doorway_look_first=look_first, seed=1)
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
                         [("pair", "a"), ("pair", "b"), ("mean", ""), ("sd", ""), ("n", "")])
        self.assertAlmostEqual(rows[0]["success_rate_difference"], 1 / 3)
        self.assertEqual(rows[0]["last_delivery_seconds_difference"], -100)
        self.assertIsNone(rows[1]["last_delivery_seconds_difference"])
        mean_row, sd_row, n_row = rows[2:]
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
        self.assertEqual(rows[-1]["success_rate_difference"], 1)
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
        self.assertEqual(list(summary[0]), OLD_COLUMNS + NEW_COLUMNS)
        self.assertIn(("s4", "fixed_order"), {(r["scenario"], r["policy"])
                                              for r in read_csv(self.output / "aggregate.csv")})
        # ...but not in the paired differences.
        differences = read_csv(self.output / "paired_differences.csv")
        self.assertEqual({r["scenario"] for r in differences}, {"s1"})
        self.assertEqual([r["row_type"] for r in differences], ["pair", "mean", "sd", "n"])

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
                         [("pair", "same"), ("mean", ""), ("sd", ""), ("n", "")])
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


if __name__ == "__main__":
    unittest.main()
