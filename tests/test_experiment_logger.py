import json
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

from experiments.metrics import calculate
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

    def test_keeps_one_navigation_feedback_per_attempt_per_second(self):
        stream = [  # (time, event type, attempt, source), in run order
            (0.0, "navigation_feedback", "a1", "task_manager"),
            (0.1, "state_changed", "a1", "task_manager"),
            (0.4, "navigation_feedback", "a1", "task_manager"),
            (0.5, "navigation_feedback", "a2", "task_manager"),
            (0.6, "navigation_feedback", "a1", "task_manager_ros"),
            (0.99, "navigation_feedback", "a1", "task_manager"),
            (1.0, "navigation_feedback", "a1", "task_manager"),
            (1.2, "navigation_feedback", "a2", "task_manager"),
            (1.5, "navigation_feedback", "a1", "task_manager"),
            (1.5, "blockage_observed", "a1", "task_manager"),
            (2.2, "navigation_feedback", "a1", "task_manager"),
        ]
        events = [dict(run_id="run", source=source, sequence=n, timestamp=t, event_type=kind,
                       request_id="r", attempt_id=attempt, details={})
                  for n, (t, kind, attempt, source) in enumerate(stream, 1)]
        with tempfile.TemporaryDirectory() as directory:
            for period, kept in ((1.0, [1, 2, 4, 5, 7, 10, 11]), (0, list(range(1, 12))),
                                 (2.5, [1, 2, 4, 5, 10])):
                with self.subTest(feedback_period_s=period):
                    logger = ExperimentLogger(directory, feedback_period_s=period)
                    for event in events + events:  # repeats are still written once
                        logger.write_event(event)
                    saved = [json.loads(line)["sequence"] for line in logger.path.read_text().splitlines()]
                    self.assertEqual(saved, kept)

    def test_feedback_period_must_be_zero_or_more_seconds(self):
        with tempfile.TemporaryDirectory() as directory:
            for period in (-1, float("nan"), float("inf"), "1", True, None):
                with self.subTest(feedback_period_s=period):
                    with self.assertRaises(ValueError):
                        ExperimentLogger(directory, feedback_period_s=period)
            self.assertEqual(list(Path(directory).iterdir()), [])

    def test_core_and_metrics_keep_everything_they_need(self):
        def delivery(directory, period):
            clock = ManualClock()
            manager = TaskManager(MockNavigation(), MockPathCosts(), clock=clock, run_id="test",
                                  logger=ExperimentLogger(directory, feedback_period_s=period))
            manager.set_readiness(True, "owner")
            manager.add(DeliveryRequest("delivery", "room_1", 3, 0))
            attempt = manager.dispatch()
            manager.on_goal_response(attempt.attempt_id, True)
            for _ in range(12):  # three seconds of feedback at 4 Hz
                self.assertTrue(manager.on_feedback(attempt.attempt_id, {"distance_remaining": 1.0}))
                clock.advance(0.25)
            manager.on_result(attempt.attempt_id, NavigationOutcome.SUCCEEDED)
            return manager

        def feedback_times(events):
            return [e["timestamp"] for e in events if e["event_type"] == "navigation_feedback"]

        with tempfile.TemporaryDirectory() as directory:
            thinned, full = delivery(directory, 1.0), delivery(directory, 0)
            saved = [json.loads(line) for line in thinned.logger.path.read_text().splitlines()]
            # The core (and so the ROS topic) still has every feedback event.
            self.assertEqual(len(feedback_times(thinned.events)), 12)
            self.assertEqual(feedback_times(saved), [0, 1.0, 2.0])
            self.assertEqual([e for e in saved if e["event_type"] != "navigation_feedback"],
                             [e for e in thinned.events if e["event_type"] != "navigation_feedback"])
            # Metrics read the same results from the thinned and the full log.
            results = []
            for manager in (thinned, full):
                summary, rows = calculate(manager.logger.path)
                del summary["folder"], rows[0]["folder"]
                results.append((summary, rows))
            self.assertEqual(results[0], results[1])
            self.assertEqual(results[0][0]["delivered"], 1)
