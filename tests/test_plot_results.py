import contextlib
import csv
import io
import json
import shutil
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from experiments import metrics, plot_results
from experiments.run_pair import run
from experiments.scenario_input import load
from task_manager.policy import PolicyConfig

try:
    import matplotlib  # noqa: F401
except ImportError:  # pragma: no cover - depends on the environment
    matplotlib = None

SCENARIOS = ("s1", "s3", "s4")


def make_mock_dataset(root):
    """Run the mock backend for both policies of s1, s3 and s4; returns {scenario: pair_id}."""
    pairs = {}
    for scenario in SCENARIOS:
        pair_id = f"{scenario}pair"
        source = load(scenario, None, simulate_trolley=True)
        for mode in plot_results.POLICIES:
            run(pair_id, scenario, mode, PolicyConfig(), source, output=root)
        pairs[scenario] = pair_id
    return pairs


def run_metrics(inputs, output):
    with patch.object(sys, "argv", ["metrics", "--input", str(inputs), "--output", str(output)]), \
            contextlib.redirect_stdout(io.StringIO()):
        metrics.main()


def plot(*args):
    out = io.StringIO()
    with contextlib.redirect_stdout(out):
        plot_results.main([str(a) for a in args])
    return out.getvalue()


class HelperTests(unittest.TestCase):
    """These need no matplotlib."""

    def test_to_number_skips_empty_and_non_finite(self):
        self.assertEqual(plot_results.to_number("3.5"), 3.5)
        for text in ("", None, "abc", "nan", "inf"):
            self.assertIsNone(plot_results.to_number(text))

    def test_natural_scenario_order(self):
        self.assertEqual(sorted(["s10", "s2", "s1"], key=plot_results.natural_key), ["s1", "s2", "s10"])

    def test_variant_groups_stay_apart_and_empty_metrics_are_skipped(self):
        rows = [dict(scenario="s4", variant="", policy="adaptive", pair_id="a", last_delivery_seconds="10"),
                dict(scenario="s4", variant="attempt_timeout_s:=60", policy="adaptive", pair_id="b",
                     last_delivery_seconds="20"),
                dict(scenario="s4", variant="", policy="adaptive", pair_id="c", last_delivery_seconds=""),
                dict(scenario="s4", variant="", policy="other", pair_id="d", last_delivery_seconds="5")]
        groups = plot_results.metric_values(rows, "last_delivery_seconds", 1)
        self.assertEqual(groups[("s4", "", "", "", "")]["adaptive"], [("a", 10.0)])
        self.assertEqual(groups[("s4", "", "", "", "attempt_timeout_s:=60")]["adaptive"], [("b", 20.0)])
        self.assertEqual(plot_results.metric_values(rows, "no_such_column", 1), {})
        self.assertEqual(plot_results.group_label(("s4", "", "", "", "x:=1")), "s4\nx:=1")

    def test_runs_with_different_robots_or_settings_are_not_mixed(self):
        base = dict(scenario="s3", backend="gazebo_nav2", doorway_look_first="True", variant="",
                    policy="adaptive", last_delivery_seconds="10")
        rows = [dict(base, robot="carehome_delivery_robot", pair_id="a"),
                dict(base, robot="turtlebot3_burger", pair_id="b", last_delivery_seconds="30"),
                dict(base, robot="carehome_delivery_robot", pair_id="c", doorway_look_first="False")]
        groups = plot_results.metric_values(rows, "last_delivery_seconds", 1)
        self.assertEqual(len(groups), 3)
        keys = sorted(groups, key=plot_results.group_sort_key)
        labels = {plot_results.group_label(key, keys) for key in keys}
        self.assertEqual(labels, {"s3\ncustom robot\nlook-first", "s3\nTurtleBot\nlook-first",
                                  "s3\ncustom robot\nno look-first"})
        # A setting that is the same everywhere is not repeated in the labels.
        same = [key for key in keys if key[2] == "carehome_delivery_robot" and key[3] == "True"]
        self.assertEqual(plot_results.group_label(same[0], same), "s3")

    def test_differences_come_from_the_paired_file_or_from_summary(self):
        summary = [dict(scenario="s3", pair_id="p", policy="fixed_order", postponements="1", variant="v"),
                   dict(scenario="s3", pair_id="p", policy="adaptive", postponements="4", variant="v"),
                   dict(scenario="s3", pair_id="q", policy="adaptive", postponements="4", variant="v")]
        paired = [dict(row_type="pair", scenario="s3", pair_id="p", success_rate_difference="0.5"),
                  dict(row_type="mean", scenario="s3", pair_id="", success_rate_difference="0.5")]
        key = ("s3", "", "", "", "v")
        self.assertEqual(plot_results.pair_differences(summary, paired, "success_rate", 100), {key: [50.0]})
        # postponements is not in the paired file: worked out from the complete pair only
        self.assertEqual(plot_results.pair_differences(summary, paired, "postponements", 1), {key: [3.0]})
        self.assertEqual(plot_results.pair_differences(summary, [], "postponements", 1), {key: [3.0]})

    def test_default_timeline_pair_is_the_lowest_seed_not_the_first_random_id(self):
        with tempfile.TemporaryDirectory() as directory:
            pairs = {}
            for pair_id, scenario, seed in (("aaa", "s3", 2), ("zzz", "s3", 1), ("mmm", "s4", 3), ("bbb", "s1", 1)):
                legs = {}
                for policy in plot_results.POLICIES:
                    run = Path(directory) / pair_id / policy
                    run.mkdir(parents=True)
                    (run / "manifest.json").write_text(json.dumps(dict(scenario=scenario, seed=seed)))
                    legs[policy] = run
                pairs[pair_id] = legs
            self.assertEqual(plot_results.default_timeline_pairs(pairs), ["zzz", "mmm"])

    def test_event_parsing_skips_garbage(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "events.jsonl"
            path.write_text('not json\n[1]\n{"no_type": 1}\n{"event_type": "x"}\n', encoding="utf-8")
            self.assertEqual(plot_results.load_events(path), [{"event_type": "x"}])
            self.assertEqual(plot_results.load_events(Path(directory) / "missing"), [])

    def test_build_timeline_from_minimal_events(self):
        def event(t, kind, request=None, attempt=None, **details):
            return dict(source="task_manager", timestamp=t, event_type=kind, request_id=request,
                        attempt_id=attempt, details=details)

        events = [event(0, "run_started"), event(10, "ownership_changed", ready=True),
                  event(12, "request_accepted", "r1", destination_id="room_2", priority=3, created_at=10),
                  event(12, "state_changed", "r1", new_state="PENDING"),
                  event(12, "goal_submitted", "r1", "a1", destination_id="room_2"),
                  event(12, "state_changed", "r1", "a1", new_state="ACTIVE"),
                  event(40, "waiting_started", "r1", "a1", reason="blockage_grace"),
                  event(50, "navigation_result", "r1", "a1", outcome="CANCELLED"),
                  event(50, "state_changed", "r1", "a1", new_state="POSTPONED"),
                  event(70, "state_changed", "r1", new_state="PENDING"),
                  event(70, "goal_submitted", "r1", "a2"),  # no result: ends when the request is delivered
                  event(90, "state_changed", "r1", "a2", new_state="DELIVERED"),
                  event(95, "something_new", "r1"),
                  dict(source="task_manager", timestamp=96, event_type="state_changed", request_id="r1",
                       details=None)]
        with tempfile.TemporaryDirectory() as directory:
            run_folder = Path(directory)
            (run_folder / "events.jsonl").write_text("\n".join(json.dumps(e) for e in events), encoding="utf-8")
            (run_folder / "manifest.json").write_text(json.dumps(
                dict(ready_at=10, stopped_at=100, trolley_absent_at=60, scenario="s3")), encoding="utf-8")
            timeline = plot_results.build_timeline(run_folder)
        self.assertEqual(timeline["end"], 90)
        self.assertEqual(timeline["trolley_absent_at"], 50)
        (request,) = timeline["requests"]
        self.assertEqual((request["room"], request["priority"], request["created"]), ("room_2", 3, 0))
        self.assertEqual(request["attempts"], [(2, 40, "CANCELLED", 30), (60, 80, None, None)])
        self.assertEqual([kind for _, _, kind in request["waits"]], ["waiting", "postponed", "waiting"])
        self.assertEqual(request["final"], ("DELIVERED", 80))
        self.assertEqual(plot_results.request_label(request), "Room 2 (P3)")

    def test_resolve_pair(self):
        pairs = {"abc123": {}, "abd456": {}}
        self.assertEqual(plot_results.resolve_pair(pairs, "abc123"), "abc123")
        self.assertEqual(plot_results.resolve_pair(pairs, "pair-abc"), "abc123")
        with self.assertRaisesRegex(ValueError, "ambiguous"):
            plot_results.resolve_pair(pairs, "ab")
        with self.assertRaisesRegex(ValueError, "no pair 'zzz'"):
            plot_results.resolve_pair(pairs, "zzz")
        with self.assertRaises(ValueError):
            plot_results.resolve_pair(pairs, "")


@unittest.skipIf(matplotlib is None, "matplotlib is not installed")
class FigureTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.directory = tempfile.TemporaryDirectory()
        cls.root = Path(cls.directory.name)
        cls.outputs = cls.root / "outputs"
        cls.pairs = make_mock_dataset(cls.outputs)
        cls.results = cls.root / "results"
        run_metrics(cls.outputs, cls.results)

    @classmethod
    def tearDownClass(cls):
        cls.directory.cleanup()

    def assert_png(self, path):
        self.assertTrue(path.is_file(), path)
        data = path.read_bytes()
        self.assertGreater(len(data), 2000)
        self.assertEqual(data[:8], b"\x89PNG\r\n\x1a\n")

    def test_default_figures_are_written(self):
        figures = self.root / "default"
        message = plot("--metrics", self.results, "--outputs", self.outputs, "--figures", figures)
        for name in ("results_by_scenario.png", "paired_differences.png"):
            self.assert_png(figures / name)
        # s3 and s4 are in the dataset; s7 is not
        for scenario in ("s3", "s4"):
            self.assert_png(figures / f"timeline_{self.pairs[scenario]}.png")
        self.assertFalse((figures / f"timeline_{self.pairs['s1']}.png").exists())
        self.assertIn("Wrote 4 figures", message)

    def test_default_figures_folder_is_inside_metrics(self):
        plot("--metrics", self.results, "--outputs", self.root / "none")
        self.assert_png(self.results / "figures" / "results_by_scenario.png")
        shutil.rmtree(self.results / "figures")

    def test_explicit_timelines_and_prefixes(self):
        figures = self.root / "explicit"
        plot("--metrics", self.results, "--outputs", self.outputs, "--figures", figures,
             "--timeline", self.pairs["s1"], "s4p")
        self.assert_png(figures / f"timeline_{self.pairs['s1']}.png")
        self.assert_png(figures / f"timeline_{self.pairs['s4']}.png")
        self.assertFalse((figures / f"timeline_{self.pairs['s3']}.png").exists())

    def test_unknown_timeline_pair_fails_clearly(self):
        error = io.StringIO()
        with contextlib.redirect_stderr(error), self.assertRaises(SystemExit) as raised:
            plot("--metrics", self.results, "--outputs", self.outputs, "--figures", self.root / "bad",
                 "--timeline", "doesnotexist")
        self.assertNotEqual(raised.exception.code, 0)
        self.assertIn("no pair 'doesnotexist'", error.getvalue())
        self.assertFalse((self.root / "bad").exists())

    def test_missing_summary_fails_clearly(self):
        error = io.StringIO()
        with contextlib.redirect_stderr(error), self.assertRaises(SystemExit):
            plot("--metrics", self.root / "empty", "--outputs", self.outputs)
        self.assertIn("summary.csv", error.getvalue())

    def test_missing_optional_columns_and_files_are_tolerated(self):
        slim = self.root / "slim"
        slim.mkdir()
        with (self.results / "summary.csv").open(encoding="utf-8-sig", newline="") as stream:
            rows = list(csv.DictReader(stream))
        keep = ("scenario", "policy", "pair_id", "seed", "last_delivery_seconds", "success_rate")
        with (slim / "summary.csv").open("w", encoding="utf-8", newline="") as stream:
            writer = csv.DictWriter(stream, fieldnames=keep, extrasaction="ignore")
            writer.writeheader()
            writer.writerows(rows)
        # no paired_differences.csv, no variant column, no timeline folders, most metrics absent
        figures = self.root / "slim_figures"
        plot("--metrics", slim, "--outputs", self.root / "no_outputs", "--figures", figures)
        self.assert_png(figures / "results_by_scenario.png")
        self.assert_png(figures / "paired_differences.png")
        self.assertEqual(sorted(p.name for p in figures.iterdir()),
                         ["paired_differences.png", "results_by_scenario.png"])

    def test_variants_and_new_columns_are_drawn(self):
        extra = self.root / "variants"
        shutil.copytree(self.results, extra)
        with (extra / "summary.csv").open(encoding="utf-8-sig", newline="") as stream:
            rows = list(csv.DictReader(stream))
        fields = [*rows[0], "variant", "mean_arrival_error_m"]
        for i, row in enumerate(rows):
            row["variant"] = "attempt_timeout_s:=60" if row["scenario"] == "s4" and i % 2 else ""
            row["mean_arrival_error_m"] = "0.3" if row["policy"] == "adaptive" else "0.5"
        with (extra / "summary.csv").open("w", encoding="utf-8", newline="") as stream:
            writer = csv.DictWriter(stream, fieldnames=fields)
            writer.writeheader()
            writer.writerows(rows)
        figures = self.root / "variant_figures"
        plot("--metrics", extra, "--outputs", self.outputs, "--figures", figures)
        self.assert_png(figures / "results_by_scenario.png")
        self.assert_png(figures / "paired_differences.png")

    def test_nothing_to_plot_exits_with_a_message(self):
        empty = self.root / "novalues"
        empty.mkdir()
        (empty / "summary.csv").write_text("scenario,policy,pair_id\ns1,adaptive,a\n", encoding="utf-8")
        error = io.StringIO()
        with contextlib.redirect_stderr(error), self.assertRaises(SystemExit) as raised:
            plot("--metrics", empty, "--outputs", self.root / "no_outputs")
        self.assertNotEqual(raised.exception.code, 0)
        self.assertIn("Nothing to plot", error.getvalue())

    def test_s3_timeline_marks_trolley_removal(self):
        pair = plot_results.find_pairs(self.outputs)[self.pairs["s3"]]
        adaptive = plot_results.build_timeline(pair["adaptive"])
        self.assertIsNone(adaptive["trolley_absent_at"])  # the mock manifest has no trolley_absent_at
        manifest_path = pair["adaptive"] / "manifest.json"
        manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
        patched = self.root / "s3_copy"
        shutil.copytree(pair["adaptive"], patched)
        manifest["trolley_absent_at"] = 180
        (patched / "manifest.json").write_text(json.dumps(manifest), encoding="utf-8")
        self.assertEqual(plot_results.build_timeline(patched)["trolley_absent_at"], 180 - manifest["ready_at"])
        figures = self.root / "s3_fig"
        plt = plot_results.pyplot()
        plot_results.plot_timeline("s3", {"fixed_order": pair["fixed_order"], "adaptive": patched},
                                   figures_path := self.root / "s3_timeline.png", plt)
        self.assert_png(figures_path)

    def test_mock_timeline_has_expected_requests(self):
        pair = plot_results.find_pairs(self.outputs)[self.pairs["s4"]]
        for policy in plot_results.POLICIES:
            timeline = plot_results.build_timeline(pair[policy])
            self.assertEqual(len(timeline["requests"]), 3)
            self.assertTrue(all(r["attempts"] for r in timeline["requests"]))
            priorities = [r["priority"] for r in timeline["requests"]]
            self.assertEqual(priorities, sorted(priorities, reverse=True))
            self.assertTrue(all(r["final"] for r in timeline["requests"]))


if __name__ == "__main__":
    unittest.main()
