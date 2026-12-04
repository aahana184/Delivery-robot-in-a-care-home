"""S3 recovery verdict; runs without ROS."""
from pathlib import Path
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'ros2_ws/src/carehome_task_manager'))
from carehome_task_manager.recovery import all_finished, evaluate
from carehome_task_manager.request_schedule import load_scenario

S3 = load_scenario(ROOT / 'ros2_ws/src/carehome_task_manager/config/scenarios/s3.json')
GRANT = 10.0
CLEAR = float(S3.metadata['trolley_clear_after_s'])
ROOM2 = [r.request_id for r in S3.requests if r.destination_id == 'room_2'][0]
OTHERS = [r.request_id for r in S3.requests if r.destination_id != 'room_2']


def run(room2_final, room2_at, others='DELIVERED'):
    """Statuses for a run: Room 2 tried once before and once after the removal."""
    reason = '' if room2_final == 'DELIVERED' else 'reason'
    statuses = [(ROOM2, 'ACTIVE', GRANT + 5, ''),
                (ROOM2, 'ACTIVE', GRANT + CLEAR + 20, ''),
                (ROOM2, room2_final, room2_at, reason)]
    for i, rid in enumerate(OTHERS):
        statuses.append((rid, 'ACTIVE', GRANT + 60 + i, ''))
        statuses.append((rid, others, GRANT + 90 + i, ''))
    return statuses


class EvaluateTest(unittest.TestCase):
    def test_passes_when_room2_delivered_after_removal(self):
        report = evaluate(run('DELIVERED', GRANT + CLEAR + 60), S3.requests, 'room_2', GRANT, CLEAR)
        self.assertTrue(report['passed'], report['problems'])
        self.assertEqual(report['removal_time'], GRANT + CLEAR)
        attempts = report['blocked_requests'][ROOM2]
        self.assertEqual(attempts['attempts_before_removal'], 1)
        self.assertEqual(attempts['attempts_after_removal'], 1)

    def test_fails_when_room2_never_delivered(self):
        report = evaluate(run('FAILED', GRANT + CLEAR + 90), S3.requests, 'room_2', GRANT, CLEAR)
        self.assertFalse(report['passed'])
        self.assertTrue(any(ROOM2 in p and 'FAILED' in p for p in report['problems']))

    def test_fails_when_room2_delivered_before_removal(self):
        report = evaluate(run('DELIVERED', GRANT + CLEAR - 30), S3.requests, 'room_2', GRANT, CLEAR)
        self.assertFalse(report['passed'])
        self.assertTrue(any('before the trolley removal' in p for p in report['problems']))

    def test_fails_when_another_room_is_not_delivered(self):
        report = evaluate(run('DELIVERED', GRANT + CLEAR + 60, others='FAILED'),
                         S3.requests, 'room_2', GRANT, CLEAR)
        self.assertFalse(report['passed'])

    def test_fails_without_grant_time(self):
        report = evaluate(run('DELIVERED', GRANT + CLEAR + 60), S3.requests, 'room_2', None, CLEAR)
        self.assertFalse(report['passed'])
        self.assertTrue(any('grant' in p for p in report['problems']))

    def test_missing_status_is_reported(self):
        report = evaluate([], S3.requests, 'room_2', GRANT, CLEAR)
        self.assertFalse(report['passed'])
        self.assertTrue(any('with no status' in p for p in report['problems']))

    def test_unknown_blocked_room_is_a_configuration_error(self):
        with self.assertRaises(ValueError):
            evaluate([], S3.requests, 'room_9', GRANT, CLEAR)


class AllFinishedTest(unittest.TestCase):
    def test_finished_only_when_every_request_is_terminal(self):
        statuses = run('DELIVERED', GRANT + CLEAR + 60)
        self.assertTrue(all_finished(statuses, S3.requests))
        self.assertFalse(all_finished(statuses[:-1], S3.requests))
        self.assertFalse(all_finished([(ROOM2, 'ACTIVE', 1.0, '')], S3.requests))


if __name__ == '__main__':
    unittest.main()
