import json
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

from task_manager.core import TaskManager
from task_manager.experiment_logger import ExperimentLogger
from task_manager.mocks import ManualClock, MockNavigation, MockPathCosts
from task_manager.models import DeliveryRequest, NavigationOutcome, RequestState


class LoggingTests(unittest.TestCase):
    def test_optional_setup(self):
        warn = Mock()
        self.assertIsNone(ExperimentLogger.optional("", warn))
        warn.assert_not_called()
        with tempfile.NamedTemporaryFile() as file:
            self.assertIsNone(ExperimentLogger.optional(file.name, warn))
        warn.assert_called_once()

    def test_deduplicates_by_run_source_and_sequence(self):
        with tempfile.TemporaryDirectory() as directory:
            logger = ExperimentLogger(directory)
            events = [dict(run_id=run, source=source, sequence=1)
                      for run in ("a", "b") for source in ("task_manager", "task_manager_ros")]
            for event in events * 2:
                logger.write_event(event)
            self.assertEqual([json.loads(line) for line in logger.path.read_text().splitlines()], events)

    def test_disk_failure_during_dispatch_does_not_interrupt_delivery(self):
        with tempfile.TemporaryDirectory() as directory:
            warn = Mock()
            logger = ExperimentLogger(directory, warn)
            manager = TaskManager(MockNavigation(), MockPathCosts(), clock=ManualClock(),
                                  run_id="test", logger=logger)
            manager.set_readiness(True, "owner")
            manager.add(DeliveryRequest("delivery", "room_1", 1, 0))
            with patch.object(Path, "open", side_effect=OSError("disk full")):
                attempt = manager.dispatch()
                manager.on_goal_response(attempt.attempt_id, True)
                manager.on_result(attempt.attempt_id, NavigationOutcome.SUCCEEDED)
            self.assertEqual(manager.state_of("delivery"), RequestState.DELIVERED)
            warn.assert_called_once()
