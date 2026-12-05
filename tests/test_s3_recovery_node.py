"""S3 recovery check node with real rclpy and fake messages; not Gazebo evidence."""
import importlib.util
import json
from pathlib import Path
from types import SimpleNamespace
import unittest

ROOT = Path(__file__).resolve().parents[1]
S3_FILE = ROOT / 'ros2_ws/src/carehome_task_manager/config/scenarios/s3.json'
GRANT = 10.0
REMOVAL = GRANT + 180.0


@unittest.skipUnless(importlib.util.find_spec('rclpy') and importlib.util.find_spec('carehome_interfaces'),
                     'requires a built Jazzy overlay')
class RecoveryCheckNodeTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        import rclpy
        cls.rclpy = rclpy
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        cls.rclpy.shutdown()

    def setUp(self):
        from carehome_task_manager.s3_recovery_check import RecoveryCheck
        self.node = RecoveryCheck()
        self.addCleanup(self.node.destroy_node)
        self.node._on_ownership(SimpleNamespace(run_id='run-1'))
        self.node._on_event(SimpleNamespace(
            source='task_manager', event_type='ownership_changed', run_id='run-1', timestamp=GRANT,
            details_json=json.dumps({'ready': True, 'ownership_id': 'grant-1'})))

    def status(self, request_id, state, timestamp, run_id='run-1'):
        self.node._on_status(SimpleNamespace(run_id=run_id, request_id=request_id, state=state,
                                             timestamp=timestamp, reason=''))

    def others_delivered(self):
        for request_id, at in (('s3-r2', 60.0), ('s3-r3', 120.0)):
            self.status(request_id, 'ACTIVE', at - 40)
            self.status(request_id, 'DELIVERED', at)

    def test_scenario_path_returns_the_file_and_rejects_a_missing_one(self):
        from carehome_task_manager.s3_recovery_check import scenario_path
        self.assertEqual(scenario_path('s3', str(S3_FILE)), S3_FILE)
        with self.assertRaises(ValueError):
            scenario_path('s3', str(S3_FILE.with_name('missing.json')))

    def test_timeout_parameter_is_read(self):
        self.assertEqual(self.node.timeout_s, 3600.0)
        self.assertEqual(self.node.request_timeout_s, 900)

    def test_run_limit_uses_the_latest_status_or_ownership_time(self):
        limit = GRANT + 900 + 60
        self.assertIsNone(self.node.latest_run_time())
        self.assertFalse(self.node.run_limit_passed())
        self.status('s3-r1', 'ACTIVE', limit - 1)
        self.assertFalse(self.node.run_limit_passed())
        self.status('s3-r1', 'ACTIVE', limit + 1, run_id='old-run')  # another run: ignored
        self.assertFalse(self.node.run_limit_passed())
        self.node._on_ownership(SimpleNamespace(run_id='run-1', timestamp=limit + 1))
        self.assertEqual(self.node.latest_run_time(), limit + 1)
        self.assertTrue(self.node.run_limit_passed())
        self.assertIn('run-time limit', self.node.run_limit_text())
        report = self.node.report(timed_out=True)
        self.assertFalse(report['passed'])
        self.assertTrue(any('run-time limit' in p for p in report['problems']))

    def test_new_run_resets_the_run_clock_time(self):
        self.node._on_ownership(SimpleNamespace(run_id='run-1', timestamp=5000.0))
        self.node._on_ownership(SimpleNamespace(run_id='run-2', timestamp=12.0))
        self.node._on_event(SimpleNamespace(
            source='task_manager', event_type='ownership_changed', run_id='run-2', timestamp=10.0,
            details_json=json.dumps({'ready': True, 'ownership_id': 'grant-2'})))
        self.assertEqual(self.node.latest_run_time(), 12.0)
        self.assertFalse(self.node.run_limit_passed())

    def test_stall_timer_restarts_whenever_the_run_clock_moves(self):
        node = self.node
        # A whole-number start keeps start + limit - start exactly limit. With a
        # real time.monotonic() value the sum can round down a hair, and the test
        # then failed whenever the clock was just below a power of two.
        node.progress_wall = start = 1000.0
        limit = node.timeout_s
        self.assertFalse(node.stalled(start + limit - 1))
        self.assertTrue(node.stalled(start + limit))
        # new run-clock time arrives late in the wait: the timer starts again
        node._on_ownership(SimpleNamespace(run_id='run-1', timestamp=20.0))
        self.assertFalse(node.stalled(start + limit))
        self.assertFalse(node.stalled(start + 2 * limit - 1))
        self.assertTrue(node.stalled(start + 2 * limit))
        # the same run-clock time again is not progress
        node._on_ownership(SimpleNamespace(run_id='run-1', timestamp=20.0))
        self.assertTrue(node.stalled(start + 2 * limit))

    def test_keep_waiting_stops_when_finished_past_the_limit_or_stalled(self):
        node = self.node
        node.progress_wall = start = 1000.0  # exact sums; see the stall timer test
        self.assertTrue(node.keep_waiting(start + 1))
        self.assertFalse(node.keep_waiting(start + node.timeout_s))
        node._on_ownership(SimpleNamespace(run_id='run-1', timestamp=GRANT + 900 + 61))
        self.assertFalse(node.keep_waiting(node.progress_wall + 1))  # past the run limit

    def test_keep_waiting_stops_once_every_request_is_finished(self):
        self.status('s3-r1', 'DELIVERED', 300.0)
        self.others_delivered()
        self.assertTrue(self.node.finished())
        self.assertFalse(self.node.keep_waiting(self.node.progress_wall + 1))

    def test_recovered_run_passes(self):
        self.status('s3-r1', 'ACTIVE', 15.0)
        self.status('s3-r1', 'POSTPONED', 50.0)
        self.others_delivered()
        self.assertFalse(self.node.finished())
        self.status('s3-r1', 'ACTIVE', REMOVAL + 20)
        self.status('s3-r1', 'DELIVERED', REMOVAL + 80)
        self.status('s3-r9', 'DELIVERED', 1.0)  # not a scenario request: ignored
        self.status('s3-r1', 'FAILED', 5.0, run_id='old-run')  # another run: ignored
        self.assertTrue(self.node.finished())
        report = self.node.report(timed_out=False)
        self.assertTrue(report['passed'], report['problems'])
        self.assertEqual(report['blocked_requests']['s3-r1']['attempts_after_removal'], 1)
        self.assertTrue(report['room_2_postponed'])
        self.assertEqual(report['delivery_order'], ['s3-r2', 's3-r3', 's3-r1'])

    def test_room2_failure_fails_and_a_rejected_goal_counts_as_finished(self):
        self.status('s3-r1', 'ACTIVE', 15.0)
        self.status('s3-r1', 'FAILED', 120.0)
        self.others_delivered()
        self.assertTrue(self.node.finished())
        self.assertFalse(self.node.report(timed_out=False)['passed'])
        self.status('s3-r3', 'REJECTED', 130.0)
        self.assertTrue(self.node.finished())


if __name__ == '__main__':
    unittest.main()
