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

    def removal_log(self, *gz_outputs):
        """Run the real remove_model on faked gz calls (each a stdout, or None for a
        timed-out call) at run times 200 and 206; return the success log line."""
        import subprocess
        from carehome_task_manager import world_events
        calls = [subprocess.CompletedProcess([], 255, '', 'timed out') if out is None
                 else subprocess.CompletedProcess([], 0, out, '') for out in gz_outputs]
        node = self.sender()
        with patch.object(world_events.subprocess, 'run', side_effect=calls), \
                patch.object(world_events.time, 'sleep'):
            node._clear_trolley_if_due(200.)
            node._clear_trolley_if_due(206.)
        self.assertTrue(node.trolley_cleared)
        self.assertFalse(node.trolley_failed)
        return node.logger.info.call_args[0][0]

    def test_removal_log_gives_the_accepted_call_when_a_retry_only_confirms_it(self):
        # Attempt 1: Gazebo accepts the remove call, but every 'is it gone?'
        # check times out. Attempt 2 finds it already gone without a new call.
        text = self.removal_log('- doorway_trolley\n', 'data: true\n', *[None] * 10,
                                'No models in world [1]\n')
        self.assertIn('at run time 200.0 s (180 s after the grant)', text)

    def test_removal_log_never_gives_a_time_before_the_trolley_was_last_seen(self):
        # Attempt 1 at 200: accepted, but the trolley stays. Attempt 2 at 206 still
        # sees it, and its call times out. Attempt 3 at 211 finds it gone. Only
        # attempt 3 can vouch for the removal, so the log gives 211, not 200.
        import subprocess
        from carehome_task_manager import world_events
        present, accepted = '- doorway_trolley\n', 'data: true\n'
        outputs = [present, accepted, *[present] * 10, present, None, 'No models in world [1]\n']
        calls = [subprocess.CompletedProcess([], 255, '', 'Service call timed out') if out is None
                 else subprocess.CompletedProcess([], 0, out, '') for out in outputs]
        node = self.sender()
        with patch.object(world_events.subprocess, 'run', side_effect=calls), \
                patch.object(world_events.time, 'sleep'):
            for now in (200., 206., 211.):
                node._clear_trolley_if_due(now)
        self.assertTrue(node.trolley_cleared)
        self.assertFalse(node.trolley_failed)
        self.assertIn('at run time 211.0 s (191 s after the grant)', node.logger.info.call_args[0][0])

    def test_removal_log_uses_the_confirming_attempt_if_the_checks_still_saw_it(self):
        # Attempt 1 at 200: accepted, but every 'is it gone?' check still lists the
        # trolley. Attempt 2 at 206 finds it gone with no new call, so it went
        # after 200: the log gives 206.
        present = '- doorway_trolley\n'
        text = self.removal_log(present, 'data: true\n', *[present] * 10, 'No models in world [1]\n')
        self.assertIn('at run time 206.0 s (186 s after the grant)', text)

    def test_removal_log_gives_the_retry_when_the_retry_removed_it(self):
        # Attempt 1: the call is accepted but the trolley stays. Attempt 2 sees it,
        # calls remove again, and only then is it gone.
        present, accepted = '- doorway_trolley\n', 'data: true\n'
        text = self.removal_log(present, accepted, *[present] * 10,
                                present, accepted, 'No models in world [1]\n')
        self.assertIn('at run time 206.0 s (186 s after the grant)', text)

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
