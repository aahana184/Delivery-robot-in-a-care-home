"""Blockage detector logic; runs without ROS."""
import json
import math
from pathlib import Path
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'ros2_ws/src/carehome_navigation'))
sys.path.insert(0, str(ROOT))
from carehome_navigation.blockage_detector import (BLOCKED, PROGRESS, UNKNOWN, AttemptProgress,
                                                   BlockageDetector, DetectorConfig)
from task_manager.policy import BlockageObservation, BlockageStatus

TRACES = json.loads((ROOT / 'tests/fixtures/nav2_distance_traces.json').read_text())
# The task manager cancels only after this much continuous BLOCKED evidence.
POLICY_GRACE_S = 20.0


def replay(distances, config, interval, positions=None, goal=None):
    """Feed one sample every ``interval`` s and assess once a second.
    Returns a list of (time, status)."""
    progress = AttemptProgress(config, goal)
    timeline = []
    for i, distance in enumerate(distances):
        t = i * interval
        progress.on_feedback(t, distance, None if positions is None else positions[i])
        for k in range(int(interval)):
            timeline.append((t + k, progress.assess(t + k)[0]))
    return timeline


def longest_blocked(timeline):
    longest = start = 0.0
    run = None
    for t, status in timeline:
        if status == BLOCKED and run is None:
            run = t
        if status != BLOCKED and run is not None:
            longest = max(longest, t - run)
            run = None
    if run is not None:
        longest = max(longest, timeline[-1][0] + 1 - run)
    return longest


class ConfigTests(unittest.TestCase):
    def test_defaults_are_valid_and_keep_evidence_continuous(self):
        config = DetectorConfig()
        self.assertGreater(config.validity_s, config.period_s)

    def test_invalid_values_are_rejected(self):
        for bad in ({'period_s': 0}, {'no_progress_s': math.nan}, {'detour_ratio': 1.0},
                    {'validity_s': 1.0, 'period_s': 1.0}, {'progress_epsilon_m': True},
                    {'clock_margin_s': 1.0}):
            with self.assertRaises(ValueError, msg=bad):
                DetectorConfig(**bad)


class AttemptProgressTests(unittest.TestCase):
    def setUp(self):
        self.config = DetectorConfig()

    def test_unknown_until_feedback_and_a_real_distance(self):
        p = AttemptProgress(self.config)
        self.assertEqual(p.assess(0)[0], UNKNOWN)
        p.on_feedback(0, 0.0)  # Nav2's first feedback before planning
        self.assertEqual(p.assess(1)[0], UNKNOWN)
        p.on_feedback(1, 6.9)
        self.assertEqual(p.assess(2)[0], PROGRESS)

    def test_steady_approach_is_progress(self):
        timeline = replay([6.9 - 0.45 * i for i in range(15)], self.config, 3)
        self.assertTrue(all(status == PROGRESS for _, status in timeline))

    def test_stall_becomes_blocked_and_recovers_on_new_best(self):
        p = AttemptProgress(self.config)
        p.on_feedback(0, 5.0)
        for t in range(1, 35):
            p.on_feedback(t, 5.1)
        self.assertEqual(p.assess(29)[0], PROGRESS)
        self.assertEqual(p.assess(30)[0], BLOCKED)
        p.on_feedback(35, 4.7)
        self.assertEqual(p.assess(35)[0], PROGRESS)

    def test_a_recovery_length_pause_is_not_blocked(self):
        # Nav2 recoveries held a clear delivery still for ~21 s in Gazebo.
        p = AttemptProgress(self.config)
        p.on_feedback(0, 9.0)
        for t in range(1, 23):
            p.on_feedback(t, 9.05)
        self.assertEqual(p.assess(22)[0], PROGRESS)

    def test_small_jitter_is_not_progress(self):
        p = AttemptProgress(self.config)
        for t in range(0, 40):
            p.on_feedback(t, 5.0 - (0.1 if t % 2 else 0.0))
        self.assertEqual(p.assess(40)[0], BLOCKED)

    def test_long_detour_is_blocked_even_while_moving(self):
        p = AttemptProgress(self.config)
        p.on_feedback(0, 6.9)
        p.on_feedback(3, 6.0)
        p.on_feedback(6, 12.0)   # 1.74x the first route and 5.1 m longer
        self.assertEqual(p.assess(6)[0], BLOCKED)

    def test_normal_route_growth_is_not_a_detour(self):
        p = AttemptProgress(self.config)
        p.on_feedback(0, 9.7)     # straight line through unmapped space
        p.on_feedback(3, 11.4)    # real route once walls are seen
        self.assertEqual(p.assess(3)[0], PROGRESS)

    def test_stale_feedback_is_unknown(self):
        p = AttemptProgress(self.config)
        p.on_feedback(0, 5.0)
        self.assertEqual(p.assess(5)[0], PROGRESS)
        self.assertEqual(p.assess(5.1)[0], UNKNOWN)

    def test_straight_line_progress_prevents_false_stall(self):
        # Route distance stuck near 9.5 m while walls are discovered, but the
        # robot keeps closing in on the room in a straight line.
        goal = (5.6, 8.0)
        positions = [(5.6 * i / 22, 8.0 * i / 22) for i in range(20)]  # 9.8 m -> 0.9 m away
        distances = [9.7, 9.6, 9.8, 9.5, 9.9, 9.6, 9.7, 9.5, 9.6, 9.7,
                     9.5, 9.6, 9.5, 9.5, 9.6, 9.5, 9.6, 9.5, 9.6, 9.5]  # never 0.25 m better
        route_only = replay(distances, self.config, 3)
        both = replay(distances, self.config, 3, positions, goal)
        self.assertGreaterEqual(longest_blocked(route_only), POLICY_GRACE_S)
        self.assertEqual(longest_blocked(both), 0)

    def test_straight_line_stall_without_retreat_or_detour_is_blocked(self):
        # Route stays within the detour threshold (first 6 m: limit 9.6 m) and the
        # robot hovers 1.2-1.7 m from the goal (never retreats 1.5 m), so only the
        # no-progress rule can say BLOCKED, and only because neither measure improves.
        goal = (5.6, 4.0)
        positions = [(3.9, 4.0), (4.1, 4.3), (4.4, 4.0), (4.2, 3.7)] * 12
        distances = [6.0, 6.5, 7.0, 6.2] * 12
        p = AttemptProgress(self.config, goal)
        for i, (d, xy) in enumerate(zip(distances, positions)):
            p.on_feedback(i * 3, d, xy)
        status, reason = p.assess(len(distances) * 3 - 3)
        self.assertEqual(status, BLOCKED)
        self.assertTrue(reason.startswith('no progress'), reason)

    def test_same_hovering_route_with_the_robot_closing_in_is_progress(self):
        # Negative control for the test above: identical route samples, but the
        # straight-line distance keeps shrinking, so it must not be BLOCKED.
        goal = (5.6, 8.0)
        positions = [(5.6 * i / 52, 8.0 * i / 52) for i in range(48)]
        distances = [6.0, 6.5, 7.0, 6.2] * 12
        timeline = replay(distances, self.config, 3, positions, goal)
        self.assertEqual(longest_blocked(timeline), 0)


class RetreatRuleTests(unittest.TestCase):
    """Straight-line routes between the real room goals (map frame)."""
    ROOM = {'room_1': (5.6, 0.0), 'room_2': (5.6, 4.0), 'room_3': (5.6, 8.0)}

    def drive(self, goal, waypoints, step=0.15):
        """Positions every second along straight legs at the robot's 0.15 m/s."""
        points = [waypoints[0]]
        for (x0, y0), (x1, y1) in zip(waypoints, waypoints[1:]):
            n = max(1, int(math.hypot(x1 - x0, y1 - y0) / step))
            points += [(x0 + (x1 - x0) * i / n, y0 + (y1 - y0) * i / n) for i in range(1, n + 1)]
        p = AttemptProgress(DetectorConfig(), goal)
        statuses = []
        self.closest_at = None
        closest = math.inf
        for t, xy in enumerate(points):
            # Route shrinking at driving speed the whole time, as when Nav2 follows
            # a detour, so only the straight-line rules can say BLOCKED.
            p.on_feedback(t, 30.0 - step * t, xy)
            statuses.append(p.assess(t)[0])
            distance = math.hypot(xy[0] - goal[0], xy[1] - goal[1])
            if distance < closest:
                closest, self.closest_at = distance, t
        return statuses

    def test_normal_room_to_room_trips_never_trigger(self):
        corridor_x = 3.1
        trips = {
            'nurse station to room 2': ('room_2', [(0, 0), (corridor_x, 0), (corridor_x, 4), (5.4, 4)]),
            'room 3 to room 2': ('room_2', [(5.4, 8), (corridor_x, 8), (corridor_x, 4), (5.4, 4)]),
            'room 2 to room 1': ('room_1', [(5.4, 4), (corridor_x, 4), (corridor_x, 0), (5.4, 0)]),
            'room 1 to room 3': ('room_3', [(5.4, 0), (corridor_x, 0), (corridor_x, 8), (5.4, 8)]),
        }
        for name, (room, path) in trips.items():
            self.assertNotIn(BLOCKED, self.drive(self.ROOM[room], path), name)

    def test_reaching_the_doorway_then_turning_back_is_blocked(self):
        # Up the corridor to Room 2's blocked door, then off towards Room 3.
        path = [(0, 0), (3.1, 0), (3.1, 4), (3.9, 4), (3.1, 4.5), (3.1, 8), (5.4, 8)]
        statuses = self.drive(self.ROOM['room_2'], path)
        self.assertIn(BLOCKED, statuses)
        # Within 20 s of the closest approach to the blocked door.
        self.assertLess(statuses.index(BLOCKED) - self.closest_at, 20)

    def test_moving_away_without_ever_getting_close_is_not_this_rule(self):
        statuses = self.drive(self.ROOM['room_2'], [(3.1, 0), (3.1, -1.5)])
        self.assertNotIn(BLOCKED, statuses)


class RecordedTraceTests(unittest.TestCase):
    """Route-distance traces recorded in Gazebo on 19 Nov 2026."""

    def test_stuck_runs_stay_blocked_long_enough_for_the_task_manager(self):
        for trace in TRACES['traces']:
            if trace['kind'] != 'stuck':
                continue
            timeline = replay(trace['distance_remaining_m'], DetectorConfig(), TRACES['interval_s'])
            self.assertGreaterEqual(longest_blocked(timeline), 3 * POLICY_GRACE_S, trace['name'])

    def test_normal_deliveries_never_stay_blocked_for_the_grace_period(self):
        # Route distance only (worst case: positions were not recorded).
        for trace in TRACES['traces']:
            if trace['kind'] != 'normal':
                continue
            timeline = replay(trace['distance_remaining_m'], DetectorConfig(), TRACES['interval_s'])
            self.assertLess(longest_blocked(timeline), POLICY_GRACE_S, trace['name'])


class DetectorContractTests(unittest.TestCase):
    """Observations must be accepted by the task manager's own validation."""

    def make(self, goals=None):
        d = BlockageDetector(DetectorConfig(), source='progress_detector', goals=goals)
        d.on_ownership('run-1', 'grant-1', True)
        return d

    def activate(self, d, attempt='a1', destination='room_2', t=10.0):
        d.on_status('run-1', 'req-2', destination, 'DISPATCHING', attempt, t - 0.5)
        d.on_status('run-1', 'req-2', destination, 'ACTIVE', attempt, t)

    def test_nothing_without_ready_ownership_or_active_attempt(self):
        d = BlockageDetector()
        self.assertIsNone(d.tick(5))
        d.on_ownership('run-1', 'grant-1', True)
        self.assertIsNone(d.tick(6))
        d.on_status('run-1', 'req-2', 'room_2', 'DISPATCHING', 'a1', 7)
        self.assertIsNone(d.tick(8))

    def test_stream_satisfies_the_task_manager_contract(self):
        d = self.make()
        self.activate(d, t=10.0)
        observations = []
        for t in range(10, 60):
            d.on_feedback('run-1', 'a1', t, 5.0 if t > 12 else 6.0)
            o = d.tick(t)
            if o:
                observations.append(o)
        self.assertGreater(len(observations), 40)
        ids = [o['observation_id'] for o in observations]
        self.assertEqual(len(ids), len(set(ids)))
        stamps = [o['timestamp'] for o in observations]
        self.assertEqual(stamps, sorted(stamps))
        self.assertEqual(len(stamps), len(set(stamps)))
        self.assertGreaterEqual(stamps[0], 10.0)  # never before the attempt became active
        for earlier, later in zip(observations, observations[1:]):
            self.assertGreater(earlier['valid_until'], later['timestamp'])  # continuous evidence
        for o in observations:
            # The task manager's own model accepts every field.
            BlockageObservation(run_id=o['run_id'], attempt_id=o['attempt_id'],
                                destination_id=o['destination_id'], ownership_id=o['ownership_id'],
                                observation_id=o['observation_id'], source=o['source'],
                                timestamp=o['timestamp'], valid_until=o['valid_until'],
                                status=BlockageStatus(o['status']))
            self.assertEqual((o['run_id'], o['ownership_id'], o['destination_id']),
                             ('run-1', 'grant-1', 'room_2'))
        self.assertIn(BLOCKED, {o['status'] for o in observations})

    def test_a_restarted_detector_never_repeats_observation_ids(self):
        first, second = self.make(), self.make()
        for d in (first, second):
            self.activate(d, t=10.0)
        self.assertNotEqual(first.tick(11)['observation_id'], second.tick(11)['observation_id'])

    def test_stamps_lag_the_clock_slightly_so_the_receiver_is_never_behind(self):
        d = self.make()
        self.activate(d, t=10.0)
        d.on_feedback('run-1', 'a1', 10.2, 5.0)
        o = d.tick(11.0)
        self.assertAlmostEqual(o['timestamp'], 10.9)

    def test_paused_clock_never_repeats_a_timestamp(self):
        d = self.make()
        self.activate(d, t=10.0)
        self.assertIsNotNone(d.tick(12.0))
        self.assertIsNone(d.tick(12.0))
        self.assertIsNone(d.tick(11.5))

    def test_attempt_end_stops_the_stream_and_old_feedback_is_ignored(self):
        d = self.make()
        self.activate(d, attempt='a1', t=10.0)
        self.assertIsNotNone(d.tick(11))
        d.on_status('run-1', 'req-2', 'room_2', 'CANCELLING', 'a1', 12)
        self.assertIsNone(d.tick(13))
        d.on_status('run-1', 'req-1', 'room_1', 'ACTIVE', 'b1', 14)
        d.on_feedback('run-1', 'a1', 15, 1.0)       # late feedback from the old attempt
        d.on_feedback('run-1', 'b1', 15, 4.0)
        o = d.tick(16)
        self.assertEqual((o['attempt_id'], o['destination_id']), ('b1', 'room_1'))
        self.assertEqual(d.progress.best, 4.0)

    def test_other_runs_and_revoked_ownership_are_ignored(self):
        d = self.make()
        d.on_status('run-OLD', 'req-2', 'room_2', 'ACTIVE', 'x', 10)
        self.assertIsNone(d.tick(11))
        self.activate(d, t=12)
        self.assertIsNotNone(d.tick(13))
        d.on_ownership('run-1', 'grant-1', False)
        self.assertIsNone(d.tick(14))

    def test_status_received_before_ownership_is_replayed(self):
        d = BlockageDetector()
        d.on_status('run-1', 'req-2', 'room_2', 'ACTIVE', 'a1', 10)
        d.on_ownership('run-1', 'grant-1', True)
        self.assertEqual(d.tick(11)['attempt_id'], 'a1')

    def test_finished_attempt_in_history_is_not_replayed(self):
        d = BlockageDetector()
        d.on_status('run-1', 'req-2', 'room_2', 'ACTIVE', 'a1', 10)
        d.on_status('run-1', 'req-2', 'room_2', 'DELIVERED', 'a1', 40)
        d.on_ownership('run-1', 'grant-1', True)
        self.assertIsNone(d.tick(41))

    def test_goal_from_destinations_enables_straight_line_progress(self):
        d = self.make(goals={'room_2': (5.6, 4.0)})
        self.activate(d, t=0.0)
        self.assertEqual(d.progress.goal, (5.6, 4.0))
        d.on_feedback('run-1', 'a1', 1, 6.9, (0.0, 0.0))
        self.assertAlmostEqual(d.progress.straight.value, math.hypot(5.6, 4.0))


if __name__ == '__main__':
    unittest.main()
