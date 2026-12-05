"""S3 recovery verdict; runs without ROS."""
from pathlib import Path
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'ros2_ws/src/carehome_task_manager'))
from carehome_task_manager.recovery import (RUN_LIMIT_MARGIN_S, all_finished, evaluate,
                                            past_run_limit, run_time_limit)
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

    def test_report_gives_delivery_order_and_postponement(self):
        statuses = run('DELIVERED', GRANT + CLEAR + 60)
        statuses.insert(1, (ROOM2, 'POSTPONED', GRANT + 50, ''))
        report = evaluate(statuses, S3.requests, 'room_2', GRANT, CLEAR)
        self.assertEqual(report['delivery_order'], OTHERS + [ROOM2])
        self.assertEqual(report['delivery_order_destinations'], ['room_1', 'room_3', 'room_2'])
        self.assertTrue(report['room_2_postponed'])
        self.assertTrue(report['blocked_requests'][ROOM2]['postponed_before_delivery'])

    def test_not_postponed_and_postponed_after_delivery_do_not_count(self):
        report = evaluate(run('DELIVERED', GRANT + CLEAR + 60), S3.requests, 'room_2', GRANT, CLEAR)
        self.assertFalse(report['room_2_postponed'])
        late = run('DELIVERED', GRANT + CLEAR + 60) + [(ROOM2, 'POSTPONED', GRANT + CLEAR + 90, '')]
        self.assertFalse(evaluate(late, S3.requests, 'room_2', GRANT, CLEAR)['room_2_postponed'])

    def test_new_report_fields_do_not_change_the_verdict(self):
        statuses = run('FAILED', GRANT + CLEAR + 90)
        report = evaluate(statuses, S3.requests, 'room_2', GRANT, CLEAR)
        self.assertFalse(report['passed'])
        self.assertEqual(report['delivery_order'], OTHERS)

    def test_unknown_blocked_room_is_a_configuration_error(self):
        with self.assertRaises(ValueError):
            evaluate([], S3.requests, 'room_9', GRANT, CLEAR)


class RunLimitTest(unittest.TestCase):
    TIMEOUT = float(S3.metadata['request_timeout_s'])

    def test_limit_is_grant_plus_request_timeout_plus_margin(self):
        self.assertEqual(run_time_limit(GRANT, self.TIMEOUT), GRANT + self.TIMEOUT + RUN_LIMIT_MARGIN_S)
        self.assertEqual(run_time_limit(GRANT, self.TIMEOUT, margin_s=0.0), GRANT + self.TIMEOUT)

    def test_limit_unknown_without_grant_or_timeout(self):
        self.assertIsNone(run_time_limit(None, self.TIMEOUT))
        self.assertIsNone(run_time_limit(GRANT, None))

    def test_not_past_the_limit_until_run_time_goes_beyond_it(self):
        limit = GRANT + self.TIMEOUT + RUN_LIMIT_MARGIN_S
        self.assertFalse(past_run_limit(GRANT, self.TIMEOUT, 100.0))
        self.assertFalse(past_run_limit(GRANT, self.TIMEOUT, limit))
        self.assertTrue(past_run_limit(GRANT, self.TIMEOUT, limit + 0.1))

    def test_never_past_the_limit_when_something_is_unknown(self):
        self.assertFalse(past_run_limit(None, self.TIMEOUT, 99999.0))
        self.assertFalse(past_run_limit(GRANT, None, 99999.0))
        self.assertFalse(past_run_limit(GRANT, self.TIMEOUT, None))


class AllFinishedTest(unittest.TestCase):
    def test_finished_only_when_every_request_is_terminal(self):
        statuses = run('DELIVERED', GRANT + CLEAR + 60)
        self.assertTrue(all_finished(statuses, S3.requests))
        self.assertFalse(all_finished(statuses[:-1], S3.requests))
        self.assertFalse(all_finished([(ROOM2, 'ACTIVE', 1.0, '')], S3.requests))


class RemovalTimeVariantsTest(unittest.TestCase):
    """s3_60 and s3_300 are judged like s3, each with its own removal time."""

    SCENARIOS = ROOT / 'ros2_ws/src/carehome_task_manager/config/scenarios'

    def statuses(self, scenario, room2_at):
        result = []
        for request in scenario.requests:
            at = room2_at if request.destination_id == 'room_2' else GRANT + 50
            result.append((request.request_id, 'ACTIVE', GRANT + 5, ''))
            result.append((request.request_id, 'DELIVERED', at, ''))
        return result

    def test_variants_carry_their_removal_time_and_the_s3_requests(self):
        for name, clear in (('s3_60', 60), ('s3_300', 300)):
            with self.subTest(scenario=name):
                scenario = load_scenario(self.SCENARIOS / f'{name}.json')
                self.assertEqual(scenario.name, name)
                self.assertEqual(scenario.metadata['trolley_clear_after_s'], clear)
                self.assertEqual(scenario.metadata['request_timeout_s'], S3.metadata['request_timeout_s'])
                self.assertEqual(scenario.metadata['world'], S3.metadata['world'])
                self.assertEqual([(r.destination_id, r.priority, r.send_at_s) for r in scenario.requests],
                                 [(r.destination_id, r.priority, r.send_at_s) for r in S3.requests])
                self.assertNotIn('pending', scenario.metadata)

    def test_room_2_must_be_delivered_after_each_variants_own_removal(self):
        for name, clear in (('s3_60', 60.0), ('s3_300', 300.0)):
            scenario = load_scenario(self.SCENARIOS / f'{name}.json')
            with self.subTest(scenario=name):
                after = evaluate(self.statuses(scenario, GRANT + clear + 40), scenario.requests,
                                 'room_2', GRANT, clear)
                self.assertTrue(after['passed'], after['problems'])
                self.assertEqual(after['removal_time'], GRANT + clear)
                before = evaluate(self.statuses(scenario, GRANT + clear - 1), scenario.requests,
                                  'room_2', GRANT, clear)
                self.assertFalse(before['passed'])
                self.assertTrue(any('before the trolley removal' in p for p in before['problems']))

    def test_a_delivery_between_the_two_removal_times_passes_only_the_early_variant(self):
        early = load_scenario(self.SCENARIOS / 's3_60.json')
        late = load_scenario(self.SCENARIOS / 's3_300.json')
        at = GRANT + 200
        self.assertTrue(evaluate(self.statuses(early, at), early.requests, 'room_2', GRANT, 60.0)['passed'])
        self.assertFalse(evaluate(self.statuses(late, at), late.requests, 'room_2', GRANT, 300.0)['passed'])

    def test_s7_has_no_trolley_removal_for_the_recovery_check(self):
        self.assertNotIn('trolley_clear_after_s', load_scenario(self.SCENARIOS / 's7.json').metadata)


if __name__ == '__main__':
    unittest.main()
