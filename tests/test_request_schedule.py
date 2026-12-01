"""Request sender schedule logic; runs without ROS."""
import json
from pathlib import Path
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'ros2_ws/src/carehome_task_manager'))
from carehome_task_manager.request_schedule import (GrantTracker, RequestSchedule,
                                                    load_scenario, parse_scenario)

SCENARIOS = ROOT / 'ros2_ws/src/carehome_task_manager/config/scenarios'
DESTINATIONS = json.loads(
    (ROOT / 'ros2_ws/src/carehome_navigation/config/carehome_destinations.json').read_text())
ROOMS = set(DESTINATIONS['destinations'])    


def request(request_id='r1', destination_id='room_1', priority=2, send_at_s=0):
    return {'request_id': request_id, 'destination_id': destination_id,
            'priority': priority, 'send_at_s': send_at_s}


def scenario(*requests):
    return {'scenario': 'test', 'requests': list(requests)}


class ParseScenarioTest(unittest.TestCase):
    def test_sorted_by_send_time_then_id(self):
        parsed = parse_scenario(scenario(request('b', send_at_s=10), request('a', send_at_s=0)))
        self.assertEqual([r.request_id for r in parsed.requests], ['a', 'b'])

    def test_rejects_invalid_priorities(self):
        for bad in (0, 4, '3', True):
            with self.subTest(priority=bad), self.assertRaises(ValueError):
                parse_scenario(scenario(request(priority=bad)))
                
    def test_rejects_invalid_send_times(self):
        for bad in (-1, float('nan'), '5', None):
            with self.subTest(send_at_s=bad), self.assertRaises(ValueError):
                parse_scenario(scenario(request(send_at_s=bad)))

    def test_rejects_duplicate_request_ids(self):
        with self.assertRaises(ValueError):
            parse_scenario(scenario(request('r1'), request('r1', destination_id='room_2')))

    def test_rejects_unknown_room(self):
        with self.assertRaises(ValueError):
            parse_scenario(scenario(request(destination_id='room_9')), known_destinations=ROOMS)

    def test_rejects_misspelt_or_invalid_extra_fields(self):
        for key, bad in (('request_timeout', 900), ('request_timeout_s', -1),
                         ('request_timeout_s', '900'), ('world', ''), ('pending', 5)):
            data = scenario(request())
            data[key] = bad
            with self.subTest(key=key, value=bad), self.assertRaises(ValueError):
                parse_scenario(data)


class RequestScheduleTest(unittest.TestCase):
    def setUp(self):
        self.parsed = parse_scenario(scenario(request('now', send_at_s=0),
                                              request('later', send_at_s=30)))

    def test_nothing_before_readiness(self):
        schedule = RequestSchedule(self.parsed.requests)
        self.assertEqual(schedule.due(1000.0), [])

    def test_times_are_relative_to_readiness(self):
        schedule = RequestSchedule(self.parsed.requests)
        schedule.start(100.0)
        self.assertEqual([r.request_id for r in schedule.due(100.0)], ['now'])
        self.assertEqual(schedule.due(129.9), [])
        self.assertEqual([r.request_id for r in schedule.due(130.0)], ['later'])
        self.assertTrue(schedule.done)

    def test_each_request_released_once(self):
        schedule = RequestSchedule(self.parsed.requests)
        schedule.start(0.0)
        released = []
        for tenth in range(600):
            released += [r.request_id for r in schedule.due(tenth / 10)]
        self.assertEqual(released, ['now', 'later'])


    def test_send_time_is_fixed_from_readiness(self):
        schedule = RequestSchedule(self.parsed.requests)
        schedule.start(100.0)
        later = schedule.due(500.0)[1]
        self.assertEqual(schedule.send_time(later), 130.0)

    def test_reset_starts_a_new_run_from_scratch(self):
        schedule = RequestSchedule(self.parsed.requests)
        schedule.start(0.0)
        schedule.due(100.0)
        schedule.reset()
        self.assertFalse(schedule.started)
        self.assertEqual(schedule.due(100.0), [])
        schedule.start(50.0)
        self.assertEqual([r.request_id for r in schedule.due(50.0)], ['now'])


class GrantTrackerTest(unittest.TestCase):
    def test_keeps_the_earliest_grant_time(self):
        grants = GrantTracker()
        grants.record('run1', 'g1', 100.0)
        grants.record('run1', 'g1', 105.0)
        self.assertEqual(grants.time_of('run1', 'g1'), 100.0)
        self.assertIsNone(grants.time_of('run2', 'g1'))

    def test_a_grant_can_only_be_used_once(self):
        grants = GrantTracker()
        self.assertFalse(grants.used('run1', 'g1'))
        grants.use('run1', 'g1')
        self.assertTrue(grants.used('run1', 'g1'))
        self.assertFalse(grants.used('run1', 'g2'))

    def test_clock_reset_forgets_grants_from_the_old_clock(self):
        grants = GrantTracker()
        grants.record('run1', 'old', 500.0)
        grants.record('run1', 'early', 3.0)
        grants.forget_after(10.0)
        self.assertIsNone(grants.time_of('run1', 'old'))
        self.assertEqual(grants.time_of('run1', 'early'), 3.0)

class ShippedScenariosTest(unittest.TestCase):
    def test_s1_to_s6_load(self):
        for name in ('s1', 's2', 's3', 's4', 's5', 's6'):
            with self.subTest(scenario=name):
                parsed = load_scenario(SCENARIOS / f'{name}.json', known_destinations=ROOMS)
                self.assertEqual(parsed.name, name)

    def test_unbuilt_scenarios_are_marked_pending(self):
        self.assertIn('pending', load_scenario(SCENARIOS / 's2.json').metadata)
        for name in ('s1', 's3', 's4', 's5', 's6'):
            self.assertNotIn('pending', load_scenario(SCENARIOS / f'{name}.json').metadata)

    def test_s3_clears_the_trolley_after_three_minutes(self):
        parsed = load_scenario(SCENARIOS / 's3.json', known_destinations=ROOMS)
        self.assertEqual(parsed.metadata['world'], 'care_home_blocked')
        self.assertEqual(parsed.metadata['trolley_clear_after_s'], 180)
        
    def test_all_scenarios_share_one_request_timeout(self):
        timeouts = {load_scenario(SCENARIOS / f's{i}.json').metadata.get('request_timeout_s')
                    for i in range(1, 7)}
        self.assertEqual(timeouts, {900})

    def test_s6_blocks_every_room(self):
        parsed = load_scenario(SCENARIOS / 's6.json', known_destinations=ROOMS)
        self.assertEqual(parsed.metadata['world'], 'care_home_all_blocked')
        self.assertEqual({r.destination_id for r in parsed.requests}, ROOMS)

        
if __name__ == '__main__':
    unittest.main()