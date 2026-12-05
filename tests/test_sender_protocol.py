"""Sender callback regressions; mocked world calls, not physical Gazebo evidence."""
import importlib.util
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch


@unittest.skipUnless(importlib.util.find_spec('rclpy'), 'requires ROS sender imports')
class SenderProtocolTests(unittest.TestCase):
    def sender(self):
        from carehome_task_manager.request_sender import RequestSender
        from carehome_task_manager.request_schedule import RequestSchedule, load_scenario
        node = RequestSender.__new__(RequestSender)
        node.ownership = SimpleNamespace(run_id='new-run')
        node.our_ids = {'s3-r1'}
        node.published, node.acknowledged, node.rejected = set(), set(), set()
        node.logger = Mock()
        node.get_logger = lambda: node.logger
        root = Path(__file__).resolve().parents[1]
        node.schedule = RequestSchedule(load_scenario(root / 'ros2_ws/src/carehome_task_manager/config/scenarios/s3.json').requests)
        node.schedule.start(20.)
        node.clear_after = 180.
        node.trolley_cleared = node.trolley_failed = False
        node.trolley_attempts = 0
        node.trolley_retry_at = None
        node.trolley_remove_state = {}
        node.trolley_removed_at = None
        node.gz_world, node.trolley_model = 'carehome', 'doorway_trolley'
        return node

    def test_ack_requires_current_owner_run_and_published_request(self):
        node = self.sender()
        status = SimpleNamespace(run_id='old-run', request_id='s3-r1', state='PENDING')
        node.ownership = None
        node._on_status(status)
        self.assertFalse(node.acknowledged)
        node.ownership = SimpleNamespace(run_id='new-run')
        node._on_status(status)
        self.assertFalse(node.acknowledged)
        status.run_id = 'new-run'
        node._on_status(status)
        self.assertFalse(node.acknowledged)
        node.published.add('s3-r1')
        node._on_status(status)
        self.assertEqual(node.acknowledged, {'s3-r1'})

    def test_due_removal_succeeds_once_at_original_grant_plus_180(self):
        node = self.sender()
        with patch('carehome_task_manager.request_sender.remove_model', return_value=(True, 'gone')) as remove:
            node._clear_trolley_if_due(199.999)
            remove.assert_not_called()
            node._clear_trolley_if_due(200.)
            node._clear_trolley_if_due(205.)
            remove.assert_called_once_with('carehome', 'doorway_trolley', node.trolley_remove_state)
            self.assertEqual(node.trolley_attempts, 1)
            self.assertTrue(node.trolley_cleared)
            self.assertFalse(node.trolley_failed)

    def test_removal_failure_remains_bounded_and_never_claims_success(self):
        node = self.sender()
        with patch('carehome_task_manager.request_sender.remove_model', return_value=(False, 'listing unavailable')) as remove:
            for now in (200., 201., 205., 206., 210., 215., 1000.):
                node._clear_trolley_if_due(now)
            self.assertEqual(remove.call_count, 3)
            self.assertEqual(node.trolley_attempts, 3)
            self.assertTrue(node.trolley_failed)
            self.assertTrue(node.trolley_cleared)  # scheduling finished, outcome() reports failure

    def test_success_log_gives_the_real_delay_after_a_retry(self):
        node = self.sender()
        results = [(False, 'listing unavailable'), (True, 'gone')]
        with patch('carehome_task_manager.request_sender.remove_model', side_effect=results):
            node._clear_trolley_if_due(200.)
            node._clear_trolley_if_due(206.)
        self.assertTrue(node.trolley_cleared)
        text = node.logger.info.call_args[0][0]
        self.assertIn('(186 s after the grant)', text)
        self.assertNotIn('(180 s', text)

    def test_success_log_gives_the_attempt_gazebo_accepted_not_the_retry(self):
        # The first remove call worked but the 'is it gone?' checks could not
        # confirm it; the retry only confirms. The trolley went at the first attempt.
        node = self.sender()

        def fake_remove(world, model, state):
            if not state.get('remove_call_ok'):
                state['remove_call_ok'] = True
                return False, 'could not list models'
            return True, 'already gone after an earlier remove call'

        with patch('carehome_task_manager.request_sender.remove_model', side_effect=fake_remove):
            node._clear_trolley_if_due(200.)
            node._clear_trolley_if_due(206.)
        self.assertTrue(node.trolley_cleared)
        text = node.logger.info.call_args[0][0]
        self.assertIn('at run time 200.0 s (180 s after the grant)', text)

    def test_one_remove_state_is_kept_across_retries_and_cleared_on_restart(self):
        node = self.sender()
        seen = []

        def fake_remove(world, model, state):
            seen.append(state)
            if len(seen) == 1:
                state['remove_call_ok'] = True
                return False, 'unconfirmed'
            return state.get('remove_call_ok', False), 'gone'

        with patch('carehome_task_manager.request_sender.remove_model', side_effect=fake_remove):
            node._clear_trolley_if_due(200.)
            node._clear_trolley_if_due(206.)
        self.assertEqual(len(seen), 2)
        self.assertIs(seen[0], seen[1])
        self.assertIs(seen[0], node.trolley_remove_state)
        self.assertTrue(node.trolley_cleared)
        self.assertFalse(node.trolley_failed)
        old_state = node.trolley_remove_state
        node.logged = set()  # _restart clears it
        node._restart('x')
        self.assertEqual(node.trolley_remove_state, {})
        self.assertIsNot(node.trolley_remove_state, old_state)
        self.assertIsNone(node.trolley_removed_at)
