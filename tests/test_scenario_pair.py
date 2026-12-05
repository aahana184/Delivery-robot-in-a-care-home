import json
import os
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch
from zipfile import ZipFile

from experiments.metrics import calculate
from experiments.run_pair import GAZEBO_LIKE_TRIP_SECONDS, run
from experiments.scenario_input import PACKAGE, load
from task_manager.policy import PolicyConfig


class ScenarioPairTests(unittest.TestCase):
    def test_delayed_request_survives_idle_period_in_both_policies(self):
        # The early Room 1 trip takes 50 s, so a request sent at 60 s finds the robot idle.
        data = {"scenario": "s5", "world": "care_home", "request_timeout_s": 900,
                "requests": [{"request_id": "early", "destination_id": "room_1",
                              "priority": 1, "send_at_s": 0},
                             {"request_id": "late", "destination_id": "room_1",
                              "priority": 3, "send_at_s": 60}]}
        with tempfile.TemporaryDirectory() as directory:
            archive = Path(directory) / "branch.zip"
            with ZipFile(archive, "w") as stream:
                stream.writestr(f"branch/{PACKAGE.as_posix()}/config/scenarios/s5.json",
                                json.dumps(data))
            source = load("s5", archive)
            with patch.dict(os.environ, CAREHOME_LOG_DIR=directory):
                for mode in ("fixed_order", "adaptive"):
                    path = run("pair", "s5", mode, PolicyConfig(), source)
                    summary, rows = calculate(path)
                    self.assertEqual((summary["policy"], summary["delivered"]), (mode, 2))
                    for key in ("world", "robot", "doorway_look_first", "seed"):
                        self.assertIn(key, summary)
                        self.assertIn(key, rows[0])
                    early, late = (next(row for row in rows if row["request_id"] == key)
                                   for key in ("early", "late"))
                    self.assertEqual(early["terminal_at"], GAZEBO_LIKE_TRIP_SECONDS["room_1"])
                    self.assertLess(early["terminal_at"], late["created_at"])
                    self.assertEqual((late["created_at"], late["admitted_at"]), (60, 60))

    def test_persistent_blockage_uses_matched_settings(self):
        requests = [{"request_id": room, "destination_id": room, "priority": priority, "send_at_s": 0}
                    for room, priority in (("room_2", 3), ("room_1", 2), ("room_3", 1))]
        data = {"scenario": "s4", "world": "care_home_blocked", "request_timeout_s": 900,
                "requests": requests}
        with tempfile.TemporaryDirectory() as directory:
            archive = Path(directory) / "branch.zip"
            with ZipFile(archive, "w") as stream:
                stream.writestr(f"{PACKAGE}/config/scenarios/s4.json", json.dumps(data))
            source = load("s4", archive)
            manifests = []
            for mode in ("fixed_order", "adaptive"):
                path = run("pair", "s4", mode, PolicyConfig(), source, output=directory)
                self.assertEqual(path.parent.parent, Path(directory) / "pair-pair")
                summary, rows = calculate(path)
                self.assertEqual((summary["failed"], summary["delivered"], summary["unfinished"]), (1, 2, 0))
                manifest = json.loads(path.with_name("manifest.json").read_text())
                self.assertEqual(manifest["sent_after_ready_s"], {r["request_id"]: 0 for r in rows})
                self.assertEqual(manifest["policy"].pop("mode"), mode)
                manifests.append(manifest)
            for key in ("pair_id", "requests", "clock", "limit_seconds", "world", "seed", "policy",
                        "detector", "git_revision", "tool_versions", "sent_after_ready_s"):
                self.assertEqual(manifests[0][key], manifests[1][key], key)

    def test_mock_s3_delivers_room_2_after_the_removal_in_both_policies(self):
        # Mock trips take about as long as clear Gazebo trips, so (as in Gazebo) both
        # controllers still have a Room 2 attempt left when the trolley goes at 180 s.
        data, requests = load("s3", simulate_trolley=True)
        removal = data["trolley_clear_after_s"]
        with tempfile.TemporaryDirectory() as directory:
            for mode in ("adaptive", "fixed_order"):
                with self.subTest(mode=mode):
                    path = run("s3-test", "s3", mode, PolicyConfig(), (data, requests), output=directory)
                    manifest = json.loads(path.with_name("manifest.json").read_text())
                    self.assertEqual(manifest["blocked_until"], removal)
                    self.assertEqual(manifest["clear_travel_seconds"], GAZEBO_LIKE_TRIP_SECONDS)
                    summary, rows = calculate(path)
                    self.assertEqual((summary["delivered"], summary["failed"], summary["unfinished"]), (3, 0, 0))
                    room = next(row for row in rows if row["room"] == "room_2")
                    self.assertEqual(room["state"], "DELIVERED")
                    self.assertGreaterEqual(room["terminal_at"], removal + GAZEBO_LIKE_TRIP_SECONDS["room_2"])
                    events = [json.loads(line) for line in path.read_text().splitlines()]
                    tries = [e["timestamp"] for e in events if e["event_type"] == "goal_submitted"
                             and e["request_id"] == room["request_id"]]
                    self.assertLess(tries[0], removal)
                    self.assertGreaterEqual(tries[-1], removal)
                    self.assertLessEqual(len(tries), PolicyConfig().max_attempts)
                    postponed = [e["timestamp"] for e in events if e["event_type"] == "request_postponed"]
                    if mode == "adaptive":  # it put Room 2 aside while blocked and served the others
                        self.assertTrue(postponed and postponed[0] < removal)
                        self.assertLess(next(r["terminal_at"] for r in rows if r["room"] == "room_1"), removal)
                    else:
                        self.assertEqual(postponed, [])

    def test_mock_s5_urgent_request_arrives_during_a_trip_and_goes_next(self):
        data, requests = load("s5")
        urgent = next(r for r in requests if r.priority == 3)
        with tempfile.TemporaryDirectory() as directory:
            for mode in ("fixed_order", "adaptive"):
                with self.subTest(mode=mode):
                    path = run("s5-test", "s5", mode, PolicyConfig(), (data, requests), output=directory)
                    events = [json.loads(line) for line in path.read_text().splitlines()]
                    starts = [(e["timestamp"], e["details"]["destination_id"])
                              for e in events if e["event_type"] == "goal_submitted"]
                    first_trip = GAZEBO_LIKE_TRIP_SECONDS["room_1"]
                    self.assertLess(urgent.created_at, first_trip)  # sent while the robot is on its way
                    self.assertEqual(starts, [(0, "room_1"), (first_trip, "room_2"),
                                              (first_trip + GAZEBO_LIKE_TRIP_SECONDS["room_2"], "room_3")])

    def test_paired_attempts_expire_together_on_a_clear_route(self):
        # Legacy mock trips take five seconds. No blockage evidence can trigger cancellation.
        config = PolicyConfig(attempt_timeout_s=3, retry_cooldown_s=1, max_attempts=2)
        with tempfile.TemporaryDirectory() as directory:
            for mode in ("fixed_order", "adaptive"):
                with self.subTest(mode=mode):
                    path = run("deadline", "clear", mode, config, output=directory)
                    events = [json.loads(line) for line in path.read_text().splitlines()]
                    starts = [e for e in events if e["event_type"] == "goal_submitted"]
                    stops = [e for e in events if e["event_type"] == "cancellation_requested"]
                    self.assertEqual(len(starts), 6)
                    self.assertEqual([e["attempt_id"] for e in starts], [e["attempt_id"] for e in stops])
                    for start, stop in zip(starts, stops):
                        self.assertEqual(stop["timestamp"] - start["timestamp"], 3)
                        self.assertEqual(stop["details"]["reason"], "attempt_timeout")
                    summary, _ = calculate(path)
                    self.assertEqual((summary["failed"], summary["unfinished"]), (3, 0))
                    manifest = json.loads(path.with_name("manifest.json").read_text())
                    self.assertEqual(set(manifest["clear_travel_seconds"].values()), {5})

    def test_legacy_gazebo_readiness_time_does_not_shorten_whole_run(self):
        events = [
            (0, "run_started", None, {"policy_config": {"mode": "fixed_order"}}),
            (15, "ownership_changed", None, {"ready": True}),
            (16, "request_accepted", "r", {"destination_id": "room_1", "priority": 3,
                                           "created_at": 16}),
            (25, "state_changed", "r", {"new_state": "DELIVERED"}),
        ]
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "events.jsonl"
            path.write_text("".join(json.dumps(dict(run_id="test", source="task_manager",
                timestamp=t, event_type=kind, request_id=key, details=details)) + "\n"
                for t, kind, key, details in events))
            path.with_name("manifest.json").write_text(json.dumps(dict(
                run_id="test", pair_id="pair", started_at=15, limit_seconds=12, stopped_at=25)))
            summary, _ = calculate(path)
            self.assertEqual(summary["run_completion_seconds"], 25)
            self.assertEqual(summary["ready_at"], 15)
            self.assertEqual(summary["delivery_completion_seconds"], 10)
            manifest_path = path.with_name("manifest.json")
            manifest = json.loads(manifest_path.read_text())
            manifest_path.write_text(json.dumps(dict(manifest, final_states={"r": "FAILED"})))
            with self.assertRaisesRegex(ValueError, "Persisted request states"):
                calculate(path)
            manifest_path.write_text(json.dumps(dict(manifest, logging_error="disk full")))
            with self.assertRaisesRegex(ValueError, "disk full"):
                calculate(path)
