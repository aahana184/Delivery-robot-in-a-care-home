import json
import os
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch
from zipfile import ZipFile

from experiments.metrics import calculate
from experiments.run_pair import GAZEBO_LIKE_TRIP_SECONDS, run
from experiments.scenario_input import PACKAGE, SCENARIO_NAMES, has_trolley, load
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


class NewScenarioTests(unittest.TestCase):
    """s7 and the S3 removal-time variants, on the mock runner."""

    def rows(self, name, mode, directory):
        data, requests = load(name, simulate_trolley=True)
        path = run(name + "-test", name, mode, PolicyConfig(), (data, requests), output=directory)
        summary, rows = calculate(path)
        events = [json.loads(line) for line in path.read_text().splitlines()]
        return summary, {row["room"]: row for row in rows}, events

    def test_every_scenario_name_has_a_file_the_runners_can_load(self):
        self.assertEqual(SCENARIO_NAMES, ("s1", "s2", "s3", "s3_60", "s3_300", "s4", "s5", "s6", "s7"))
        for name in SCENARIO_NAMES:
            with self.subTest(scenario=name):
                data, requests = load(name)
                self.assertEqual(data["scenario"], name)
                self.assertEqual(len(requests), 3)
                self.assertEqual(has_trolley(data), name in ("s3", "s3_60", "s3_300"))
                self.assertTrue(all(r.request_id.startswith(name + "-") for r in requests))

    def test_s3_variants_differ_from_s3_only_in_the_removal_time(self):
        base, _ = load("s3")
        for name, removal in (("s3_60", 60), ("s3_300", 300)):
            with self.subTest(scenario=name):
                data, _ = load(name)
                self.assertEqual(data["trolley_clear_after_s"], removal)
                for key in ("world", "request_timeout_s"):
                    self.assertEqual(data[key], base[key])
                self.assertEqual(set(data) - {"description"}, set(base) - {"description"})
                plain = [{**r, "request_id": r["request_id"].replace(name, "s3")} for r in data["requests"]]
                self.assertEqual(plain, base["requests"])

    def test_s7_urgent_request_is_served_much_sooner_by_adaptive(self):
        data, requests = load("s7")
        urgent = next(r for r in requests if r.priority == 3)
        self.assertEqual((data["world"], urgent.destination_id, urgent.created_at), ("care_home_blocked", "room_1", 30))
        self.assertEqual({r.destination_id: (r.priority, r.created_at) for r in requests if r is not urgent},
                         {"room_2": (2, 0), "room_3": (1, 0)})
        delay = {}
        with tempfile.TemporaryDirectory() as directory:
            for mode in ("fixed_order", "adaptive"):
                with self.subTest(mode=mode):
                    summary, rooms, events = self.rows("s7", mode, directory)
                    self.assertEqual((summary["delivered"], summary["failed"], summary["unfinished"]), (2, 1, 0))
                    self.assertEqual(rooms["room_2"]["state"], "FAILED")
                    starts = [(e["timestamp"], e["details"]["destination_id"]) for e in events
                              if e["event_type"] == "goal_submitted"]
                    # Both start with the blocked Room 2 before the urgent request exists.
                    self.assertEqual(starts[0], (0, "room_2"))
                    self.assertLess(starts[0][0], urgent.created_at)
                    delay[mode] = rooms["room_1"]["terminal_at"] - urgent.created_at
                    first_urgent_start = next(t for t, room in starts if room == "room_1")
                    if mode == "fixed_order":
                        # The urgent request waits until Room 2 has used all its attempts.
                        self.assertEqual([room for _, room in starts], ["room_2"] * 3 + ["room_1", "room_3"])
                        self.assertEqual(first_urgent_start, rooms["room_2"]["terminal_at"])
                    else:
                        self.assertLess(first_urgent_start, rooms["room_2"]["terminal_at"])
                        self.assertEqual(starts.count(next(s for s in starts if s[1] == "room_1")), 1)
        self.assertEqual(delay["adaptive"], 186)
        self.assertEqual(delay["fixed_order"], 600)
        self.assertGreater(delay["fixed_order"], 3 * delay["adaptive"])

    def test_mock_s3_60_delivers_room_2_after_the_early_removal_in_both_policies(self):
        with tempfile.TemporaryDirectory() as directory:
            for mode in ("fixed_order", "adaptive"):
                with self.subTest(mode=mode):
                    summary, rooms, _ = self.rows("s3_60", mode, directory)
                    self.assertEqual((summary["delivered"], summary["failed"], summary["unfinished"]), (3, 0, 0))
                    self.assertGreaterEqual(rooms["room_2"]["terminal_at"], 60 + GAZEBO_LIKE_TRIP_SECONDS["room_2"])

    def test_mock_s3_300_uses_the_late_removal_time(self):
        with tempfile.TemporaryDirectory() as directory:
            for mode in ("fixed_order", "adaptive"):
                with self.subTest(mode=mode):
                    data, requests = load("s3_300", simulate_trolley=True)
                    path = run("s3-300", "s3_300", mode, PolicyConfig(), (data, requests), output=directory)
                    manifest = json.loads(path.with_name("manifest.json").read_text())
                    self.assertEqual((manifest["blocked_until"], manifest["blocked_destinations"]), (300, ["room_2"]))
                    summary, rows = calculate(path)
                    room = next(row for row in rows if row["room"] == "room_2")
                    if mode == "fixed_order":  # attempt 2 is cut at 380 s; attempt 3 (from 400 s) delivers
                        self.assertEqual(room["state"], "DELIVERED")
                        self.assertEqual(room["terminal_at"], 400 + GAZEBO_LIKE_TRIP_SECONDS["room_2"])
                    else:
                        # The mock sees the blockage from the first second, so adaptive has used
                        # its three Room 2 attempts before 300 s. Gazebo attempts last longer.
                        self.assertEqual(room["state"], "FAILED")
                        self.assertLess(room["terminal_at"], 300)
                    self.assertEqual(summary["delivered"], 3 if mode == "fixed_order" else 2)

    def scenario_error(self, name, **changes):
        data, _ = load("s3")
        data = {**data, "scenario": name, **changes}
        data = {key: value for key, value in data.items() if value is not ...}
        with tempfile.TemporaryDirectory() as directory:
            archive = Path(directory) / "branch.zip"
            with ZipFile(archive, "w") as stream:
                stream.writestr(f"{PACKAGE.as_posix()}/config/scenarios/{name}.json", json.dumps(data))
            try:
                load(name, archive)
            except ValueError as error:
                return str(error)
        return None

    def test_trolley_rules_follow_the_removal_time_field(self):
        self.assertIsNone(self.scenario_error("s3_60", trolley_clear_after_s=60))
        self.assertIsNone(self.scenario_error("s9", trolley_clear_after_s=45.5))  # any name with the field
        for name, changes in (("s3_60", {"trolley_clear_after_s": ...}), ("s3", {"trolley_clear_after_s": ...}),
                              ("s3_300", {"trolley_clear_after_s": 0}), ("s3_300", {"trolley_clear_after_s": None}),
                              ("s3_60", {"trolley_clear_after_s": "60"}), ("s3_60", {"trolley_clear_after_s": True}),
                              ("s3_60", {"world": "care_home"}), ("s9", {"world": "care_home"}),
                              ("s9", {"trolley_clear_after_s": float("inf")})):
            with self.subTest(name=name, changes=changes):
                self.assertIn("positive trolley removal time", self.scenario_error(name, **changes) or "")

    def test_only_the_mock_accepts_a_pending_trolley_scenario(self):
        data, _ = load("s3_60")
        data["pending"] = "not recorded yet"
        with tempfile.TemporaryDirectory() as directory:
            archive = Path(directory) / "branch.zip"
            with ZipFile(archive, "w") as stream:
                stream.writestr(f"{PACKAGE.as_posix()}/config/scenarios/s3_60.json", json.dumps(data))
                stream.writestr(f"{PACKAGE.as_posix()}/config/scenarios/s7.json",
                                json.dumps({**load("s7")[0], "pending": "not recorded yet"}))
            self.assertEqual(load("s3_60", archive, simulate_trolley=True)[0]["trolley_clear_after_s"], 60)
            for name, simulate in (("s3_60", False), ("s7", True), ("s7", False)):
                with self.assertRaisesRegex(ValueError, "not recorded yet"):
                    load(name, archive, simulate_trolley=simulate)


if __name__ == "__main__":
    unittest.main()
