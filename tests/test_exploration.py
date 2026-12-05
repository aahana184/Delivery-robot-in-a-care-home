"""Synthetic occupancy grids and action futures; no real navigation evidence."""
import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'ros2_ws/src/carehome_navigation'))
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'ros2_ws/src/carehome_task_manager'))
from carehome_navigation import exploration as ex


def room(unknown=True):
    # A sensor-built-room-shaped test grid, with an unknown strip to the east.
    w, h = 24, 20
    data = [100] * (w * h)
    for y in range(1, h - 1):
        for x in range(1, w - 1):
            data[y*w+x] = -1 if unknown and x >= 18 else 0
    return ex.Grid(w, h, 0.1, tuple(data))


class FrontierTests(unittest.TestCase):
    def test_tracking_allowance_preserves_room_doorways_but_defers_tight_opening(self):
        def doorway(rows):
            w,h=100,80;data=[0]*(w*h)
            for y in range(h):
                for x in range(w):
                    if x>=95:data[y*w+x]=-1
                    if x==50 and not (40-rows//2 <= y < 40+(rows+1)//2):
                        data[y*w+x]=100
                    if x==0 or y in (0,h-1):data[y*w+x]=100
            return ex.Grid(w,h,.05,tuple(data))
        for width in (1.2,.7,.65):
            grid=doorway(round(width/.05))
            view=ex.survey(grid,grid.world(20,40),clearance=.22,
                           goal_tolerance=.2,tracking_allowance=.1,master=grid)
            self.assertTrue(view.goals, width)
            # The .7/.65 m openings are narrower than the .42 m stopping disc,
            # so look-ins on the near side join the goals beyond them.
            self.assertTrue(all(g.x>2.5 for g in view.goals if not g.look_in))
            self.assertTrue(all(g.x<2.5 for g in view.goals if g.look_in))
            # Stopping tolerance already includes tracking displacement: .42,
            # not .52. No extra padding is added to the execution footprint.
            self.assertTrue(all(grid.clear(g.x,g.y,.42) for g in view.goals))
        grid=doorway(9)  # .45 m: nominal disk fits; no .1 m tracking reserve.
        self.assertTrue(ex.survey(grid,grid.world(20,40),clearance=.22).goals)
        padded=ex.survey(grid,grid.world(20,40),clearance=.22,
                         tracking_allowance=.1,master=grid)
        self.assertTrue(padded.start_valid)
        self.assertGreater(padded.frontier_cells,0)
        self.assertEqual(padded.goals,())  # residual work, never COMPLETE

    def test_missing_tracking_room_is_not_an_occupied_execution_footprint(self):
        grid=room()
        self.assertTrue(grid.clear(.35,1.,.22))
        view=ex.survey(grid,(.35,1.),clearance=.22,tracking_allowance=.1)
        self.assertTrue(view.start_valid)
        self.assertTrue(view.goals)  # certified short connection restores planning room
        self.assertNotIn('tracking_start_clearance',dict(view.rejections))
        for invalid in (-.1,float('inf'),float('nan')):
            with self.assertRaises(ValueError):
                ex.survey(grid,(.8,1.),tracking_allowance=invalid)

    def test_cell_centred_erosion_agrees_with_circle_to_cell_clearance(self):
        import random
        rng = random.Random(311)
        for resolution in (0.05, 0.1):
            grid = ex.Grid(33, 29, resolution, tuple(
                0 if rng.random() < .97 else rng.choice((-1, 100))
                for _ in range(33*29)))
            for radius in (.12, .22, .42):
                expected = {(x, y) for y in range(grid.height) for x in range(grid.width)
                            if grid.clear(*grid.world(x, y), radius)}
                self.assertEqual(grid.eroded_cells(radius), expected)

    def test_045_m_known_free_opening_accepts_022_m_disk_without_shrinking_it(self):
        w, h = 70, 50
        data = [100] * (w*h)
        for y in range(1, h-1):
            for x in range(1, w-1):
                data[y*w+x] = -1 if x >= 65 else 0
        for y in range(h):
            if not 21 <= y <= 29:
                data[y*w+35] = 100
        grid = ex.Grid(w, h, .05, tuple(data))
        self.assertTrue(grid.clear(*grid.world(35, 25), .22))
        self.assertFalse(grid.clear(*grid.world(35, 25), .226))
        view = ex.survey(grid, grid.world(10, 25), clearance=.22, goal_tolerance=.2)
        self.assertTrue(view.goals)
        # Goals beyond the opening are narrow; a look-in stays on the near side.
        self.assertTrue(all(g.x > 2. and g.narrow for g in view.goals if not g.look_in))
        self.assertTrue(all(g.x < 1.75 for g in view.goals if g.look_in))
        self.assertTrue(all(grid.clear(g.x, g.y, .42) for g in view.goals))

    def test_row_erosion_matches_exact_disk_offsets_for_free_unknown_and_occupied(self):
        import random
        rng = random.Random(31)
        examples = 0
        for index in range(5):
            data = tuple(0 if index == 0 or rng.random() < 0.94
                         else rng.choice((-1, 100)) for _ in range(37*31))
            grid = ex.Grid(37, 31, 0.1, data)
            for radius in (0, 0.12, 0.22, 0.42):
                expected = {(x, y) for y in range(grid.height) for x in range(grid.width)
                            if all(grid.free(x+dx, y+dy) for dx, dy in grid.disk(radius))}
                actual = grid.eroded_cells(radius)
                self.assertEqual(actual, expected)
                examples += len(actual)
        self.assertGreater(examples, 1000)

    def test_goal_clearance_includes_nav2_position_tolerance(self):
        grid = room()
        view = ex.survey(grid, (0.8, 1.0), clearance=0.22, goal_tolerance=0.2)
        self.assertTrue(view.start_valid)
        self.assertTrue(view.goals)
        for goal in view.goals:
            self.assertTrue(grid.clear(goal.x, goal.y, 0.42))
            for angle in range(0, 360, 10):
                radians = math.radians(angle)
                self.assertTrue(grid.clear(goal.x+0.2*math.cos(radians),
                                           goal.y+0.2*math.sin(radians), 0.22))

    def test_start_does_not_require_goal_tolerance_padding(self):
        # The robot is safe at its actual pose even near a known wall. Padding
        # is a goal endpoint requirement, not an excuse to reject this pose.
        view = ex.survey(room(), (0.35, 1.0), clearance=0.22, goal_tolerance=0.2)
        self.assertTrue(view.start_valid)
        self.assertTrue(view.goals)

    def test_frontier_goal_is_reachable_known_free_and_clear_of_unknown(self):
        grid = room()
        survey = ex.survey(grid, (0.8, 1.0), clearance=0.2)
        self.assertGreater(survey.frontier_cells, 0)
        self.assertTrue(survey.goals)
        for goal in survey.goals:
            self.assertTrue(grid.clear(goal.x, goal.y, 0.2))
            self.assertGreater(goal.path_length, 0)
            self.assertLess(goal.x, 1.8 - 0.2)
            self.assertAlmostEqual(goal.yaw, 0, delta=0.3)

    def test_enclosed_known_room_has_no_frontiers(self):
        survey = ex.survey(room(False), (0.8, 1.0), clearance=0.2)
        self.assertEqual(survey.frontier_cells, 0)
        self.assertTrue(survey.start_valid)
        self.assertEqual(survey.goals, ())

    def test_wall_separates_unreachable_frontiers_without_claiming_completion(self):
        grid = room()
        data = list(grid.data)
        for y in range(grid.height):
            data[y*grid.width+12] = 100
        survey = ex.survey(ex.Grid(grid.width, grid.height, grid.resolution, tuple(data)),
                           (0.8, 1.0), clearance=0.2)
        self.assertGreater(survey.frontier_cells, 0)
        self.assertEqual(survey.goals, ())

    def test_rotated_map_origin_and_resize_preserve_world_coordinates(self):
        grid = room()
        rotated = ex.Grid(grid.width, grid.height, grid.resolution, grid.data, (4, -2, math.pi/2))
        self.assertEqual(rotated.cell(*rotated.world(8, 10)), (8, 10))
        a = ex.survey(grid, (0.85, 1.05), clearance=0.2).goals[0]
        b = ex.survey(rotated, (4-1.05, -2+0.85), clearance=0.2).goals[0]
        self.assertAlmostEqual(b.x, 4-a.y)
        self.assertAlmostEqual(b.y, -2+a.x)
        self.assertAlmostEqual(b.yaw, a.yaw+math.pi/2)

    def test_invalid_grid_and_unsafe_start_fail_closed(self):
        with self.assertRaises(ValueError):
            ex.Grid(2, 2, 0.1, (0,))
        self.assertFalse(ex.survey(room(), (-10, 0), clearance=0.2).start_valid)
        self.assertFalse(room().clear(float('nan'), 0, 0.2))


class ExplorationPolicyTests(unittest.TestCase):
    def test_unsafe_footprint_waits_boundedly_for_a_fresh_reconciled_map(self):
        policy = ex.ExplorationPolicy(timeout_s=100)
        unsafe = ex.Survey(10, (), False)
        safe = ex.survey(room(), (0.8, 1.0), clearance=0.2)
        self.assertEqual(policy.choose(unsafe, 0, 1).status, 'WAIT')
        # A TF change alone cannot authorize a goal against the same old map.
        self.assertEqual(policy.choose(safe, 1, 1).status, 'WAIT')
        self.assertEqual(policy.choose(safe, 2, 2).status, 'GOAL')

    def test_new_unsafe_maps_cannot_extend_the_reconciliation_deadline(self):
        policy = ex.ExplorationPolicy(timeout_s=100)
        unsafe = ex.Survey(10, (), False)
        self.assertEqual(policy.choose(unsafe, 0, 1).status, 'WAIT')
        self.assertEqual(policy.choose(unsafe, 4, 9).status, 'WAIT')
        self.assertEqual(policy.choose(unsafe, 5, 10).status, 'FAILED')

    def test_reconciliation_never_counts_as_frontier_completion(self):
        policy = ex.ExplorationPolicy(timeout_s=100, settle_s=3)
        self.assertEqual(policy.choose(ex.Survey(0, (), False), 0, 1).status, 'WAIT')
        self.assertEqual(policy.choose(ex.Survey(0, (), True), 4, 1).status, 'WAIT')
        self.assertEqual(policy.choose(ex.Survey(0, (), True), 4, 2).status, 'WAIT')
        self.assertEqual(policy.choose(ex.Survey(0, (), True), 7, 3).status, 'COMPLETE')

    def test_no_frontiers_requires_stable_time_and_new_map_observations(self):
        policy = ex.ExplorationPolicy(timeout_s=100, settle_s=3)
        empty = ex.survey(room(False), (0.8, 1.0), clearance=0.2)
        self.assertEqual(policy.choose(empty, 1, 1).status, 'WAIT')
        self.assertEqual(policy.choose(empty, 5, 1).status, 'WAIT')
        self.assertEqual(policy.choose(empty, 5, 2).status, 'COMPLETE')

    def test_failed_candidates_retry_after_cooldown_then_partial(self):
        policy = ex.ExplorationPolicy(timeout_s=100, max_attempts=2, retry_s=3)
        view = ex.survey(room(), (0.8, 1.0), clearance=0.2)
        first = policy.choose(view, 0, 1)
        self.assertEqual(first.status, 'GOAL')
        policy.finished(first.goal, False, 1)
        self.assertEqual(policy.choose(view, 2, 2).status, 'WAIT')
        second = policy.choose(view, 5, 3)
        self.assertEqual(second.status, 'GOAL')
        policy.finished(second.goal, False, 6)
        self.assertEqual(policy.choose(view, 10, 4).status, 'PARTIAL')

    def test_success_without_map_gain_is_bounded_and_not_full_exploration(self):
        policy = ex.ExplorationPolicy(timeout_s=100, max_attempts=2, retry_s=1)
        view = ex.survey(room(), (0.8, 1.0), clearance=0.2)
        for now in (0, 2):
            selected = policy.choose(view, now, now+1)
            self.assertEqual(selected.status, 'GOAL')
            policy.finished(selected.goal, True, now)
        self.assertEqual(policy.choose(view, 5, 6).status, 'PARTIAL')

    def test_timeout_and_unreachable_frontiers_are_explicit(self):
        policy = ex.ExplorationPolicy(timeout_s=10)
        view = ex.Survey(10, (), True)
        self.assertEqual(policy.choose(view, 0, 1).status, 'PARTIAL')
        self.assertEqual(policy.choose(view, 11, 2).status, 'TIMEOUT')

    def test_residual_frontiers_after_failed_goal_cannot_disappear_into_completion(self):
        policy = ex.ExplorationPolicy(timeout_s=100)
        view = ex.survey(room(), (0.8, 1.0), clearance=0.2)
        goal = policy.choose(view, 0, 1).goal
        policy.finished(goal, False, 1)
        # A real new map with no frontier may complete; failed attempts alone cannot.
        self.assertNotEqual(policy.choose(view, 20, 2).status, 'COMPLETE')

class RunnerTests(unittest.TestCase):
    def setUp(self):
        from tests.test_ros_boundary import FakeClient
        from carehome_task_manager.nav2_bridge import Nav2Bridge
        from task_manager.mocks import ManualClock
        self.clock = ManualClock(1)
        self.client = FakeClient()
        self.bridge = Nav2Bridge(self.client, lambda a: a.destination_id,
                                 steady_clock=self.clock)
        self.runner = ex.ExplorationRunner(self.bridge, self.clock, 'run', 'session',
                                           goal_timeout_s=3, timeout_s=20)
        self.bridge.manager = self.runner.manager
        self.view = ex.survey(room(), (0.8, 1.0), clearance=0.2)

    def test_active_goal_needs_no_survey_but_still_times_out_and_waits_for_terminal(self):
        from tests.test_ros_boundary import FakeHandle
        from types import SimpleNamespace
        self.assertTrue(self.runner.needs_survey)
        self.runner.tick(self.view, 1)
        handle = FakeHandle()
        self.client.sent[0][1].set_result(handle)
        self.assertFalse(self.runner.needs_survey)
        self.clock.advance(4)
        self.runner.tick(None, 2)
        self.assertEqual(handle.cancel_calls, 1)
        handle.cancel.set_result(SimpleNamespace(return_code=0, goals_canceling=[
            SimpleNamespace(goal_id=handle.goal_id)]))
        self.assertFalse(self.runner.needs_survey)
        self.runner.tick(None, 3)
        self.assertEqual(len(self.client.sent), 1)
        handle.result.set_result(SimpleNamespace(status=5, result=SimpleNamespace(error_code=0, error_msg='')))
        self.assertTrue(self.runner.needs_survey)

    def test_goal_timeout_waits_for_terminal_result_before_retry(self):
        from tests.test_ros_boundary import FakeHandle
        from types import SimpleNamespace
        self.runner.tick(self.view, 1)
        handle = FakeHandle()
        self.client.sent[0][1].set_result(handle)
        self.clock.advance(4)
        self.runner.tick(self.view, 2)
        self.assertEqual(handle.cancel_calls, 1)
        handle.cancel.set_result(SimpleNamespace(return_code=0, goals_canceling=[
            SimpleNamespace(goal_id=handle.goal_id)]))
        self.clock.advance(1)
        self.runner.tick(self.view, 3)
        self.assertFalse(self.runner.quiescent)
        self.assertEqual(len(self.client.sent), 1)
        handle.result.set_result(SimpleNamespace(status=5, result=SimpleNamespace(error_code=0, error_msg='')))
        self.assertTrue(self.runner.quiescent)

    def test_run_timeout_cancels_pending_acceptance_and_keeps_slot(self):
        from tests.test_ros_boundary import FakeHandle
        self.runner.tick(self.view, 1)
        self.clock.advance(21)
        self.runner.tick(self.view, 2)
        self.assertEqual(self.runner.outcome, 'TIMEOUT')
        self.assertFalse(self.runner.quiescent)
        handle = FakeHandle()
        self.client.sent[0][1].set_result(handle)
        self.assertEqual(handle.cancel_calls, 1)
        self.assertFalse(self.runner.quiescent)

    @staticmethod
    def end_goal(client, status):
        from tests.test_ros_boundary import FakeHandle
        from types import SimpleNamespace
        handle = FakeHandle()
        client.sent[-1][1].set_result(handle)
        handle.result.set_result(SimpleNamespace(
            status=status, result=SimpleNamespace(error_code=0, error_msg='')))

    def test_reconcile_records_an_ended_goal_once_so_tick_does_not_repeat_it(self):
        # Catches the mission surveying again before the ended goal's cooldown exists.
        self.runner.tick(self.view, 1)
        goal = self.runner.current[1]
        self.assertFalse(self.runner.reconcile())  # goal still active: nothing to record
        self.assertIsNotNone(self.runner.current)
        self.assertEqual(self.runner.policy.eligible, {})
        self.end_goal(self.client, 6)
        self.clock.advance(1)
        self.assertTrue(self.runner.reconcile())
        self.assertIsNone(self.runner.current)
        self.assertEqual(self.runner.policy.eligible[goal.key], 2+self.runner.policy.retry_s)
        self.assertFalse(self.runner.policy.can_attempt(goal, 2))
        self.assertFalse(self.runner.reconcile())  # each goal is recorded once
        self.clock.advance(1)
        self.runner.tick(None, 2)  # and tick() afterwards does not record it again
        self.assertEqual(self.runner.policy.eligible[goal.key], 2+self.runner.policy.retry_s)

    def test_reconcile_then_tick_leaves_the_same_state_as_tick_alone(self):
        from tests.test_ros_boundary import FakeClient
        from carehome_task_manager.nav2_bridge import Nav2Bridge
        from task_manager.mocks import ManualClock
        view = ex.survey(room(), (0.8, 1.0), clearance=0.2, master=room())
        self.assertTrue(all(g.evidence for g in view.goals))  # deferral is exercised too
        results = []
        for use_reconcile in (False, True):
            clock, client = ManualClock(1), FakeClient()
            bridge = Nav2Bridge(client, lambda a: a.destination_id, steady_clock=clock)
            runner = ex.ExplorationRunner(bridge, clock, 'run', 'session', timeout_s=100)
            bridge.manager = runner.manager
            runner.tick(view, 1)
            # A success, a failure and a failure with only transient evidence.
            for revision, status, interrupted in ((2, 4, False), (3, 6, False), (4, 6, True)):
                runner.evidence_interrupted = interrupted
                self.end_goal(client, status)
                clock.advance(1)
                if use_reconcile:
                    self.assertTrue(runner.reconcile())
                    self.assertFalse(runner.evidence_interrupted)  # used up by this goal
                runner.tick(view, revision)
            policy = runner.policy
            results.append((policy.eligible, policy.deferred, policy.initial_failures,
                            policy.sensed, policy.attempts, policy.pose_attempts,
                            policy.total_attempts, policy.deferred_since, runner.last_choice,
                            runner.evidence_interrupted, len(client.sent),
                            runner.current and runner.current[1]))
        self.assertEqual(results[0], results[1])

    def test_reconcile_leaves_run_timeout_and_stopped_runs_to_tick(self):
        self.assertFalse(self.runner.reconcile())  # nothing sent yet
        self.runner.tick(self.view, 1)
        self.end_goal(self.client, 6)
        self.clock.advance(21)  # past the 20 s run budget
        self.assertFalse(self.runner.reconcile())
        self.assertIsNotNone(self.runner.current)
        self.runner.tick(None, 2)
        self.assertEqual(self.runner.outcome, 'TIMEOUT')
        self.assertEqual(self.runner.policy.eligible, {})  # as before: not recorded
        self.assertFalse(self.runner.reconcile())  # a stopped run records nothing

class FrontierSafetyRegressions(unittest.TestCase):
    def test_goal_advances_close_enough_to_frontier_to_gain_sensor_information(self):
        goal = ex.survey(room(), (0.8, 1.0), clearance=0.2).goals[0]
        self.assertGreater(goal.x, 1.8-0.5)

    def test_free_space_at_map_edge_remains_a_frontier(self):
        grid = ex.Grid(20, 20, 0.1, (0,)*400)
        self.assertGreater(ex.survey(grid, (1, 1), clearance=0.2).frontier_cells, 0)

class PoseClearanceTests(unittest.TestCase):
    def test_arbitrary_pose_offset_inside_grid_cell_cannot_overstate_clearance(self):
        grid = room(False)
        self.assertFalse(grid.clear(0.31, 1.0, 0.22))  # wall ends at x=0.1
        self.assertTrue(grid.clear(0.35, 1.0, 0.22))
