import json
import os
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch
from zipfile import ZipFile

from experiments.metrics import calculate
from experiments.run_pair import run
from experiments.scenario_input import PACKAGE, load
from task_manager.policy import PolicyConfig


class ScenarioPairTests(unittest.TestCase):
    def test_delayed_request_survives_idle_period_in_both_policies(self):
        data = {"scenario": "s5", "world": "care_home", "request_timeout_s": 900,
                "requests": [{"request_id": "early", "destination_id": "room_1",
                              "priority": 1, "send_at_s": 0},
                             {"request_id": "late", "destination_id": "room_1",
                              "priority": 3, "send_at_s": 30}]}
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
                    late = next(row for row in rows if row["request_id"] == "late")
                    self.assertEqual((late["created_at"], late["admitted_at"]), (30, 30))
