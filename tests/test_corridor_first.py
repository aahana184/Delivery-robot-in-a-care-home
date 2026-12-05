"""Corridor-first ranking and door look-ins: synthetic, world-geometry and recorded grids.

No live navigation evidence. The custom robot's stopping disc (0.42 m clearance
+ 0.2 m stop tolerance = 0.62 m) does not fit a 1.1-1.2 m room door; the
TurtleBot's (0.22 + 0.2 = 0.42 m) does.
"""
from collections import deque
from concurrent.futures import Future
import gzip
import json
import math
from pathlib import Path
import subprocess
import sys
import tempfile
from types import SimpleNamespace as S
import unittest
from unittest import mock

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'ros2_ws/src/carehome_navigation'))
from carehome_navigation import exploration as ex
from carehome_navigation.preflight import CandidatePreflight
from tests.test_care_home_layout import collision_boxes

CUSTOM = dict(clearance=.42, goal_tolerance=.2, tracking_allowance=.1, corridor_first=True)
TURTLEBOT = dict(clearance=.22, goal_tolerance=.2, tracking_allowance=.1)


def corridor_with_rooms(narrow_door=22, wide_door=32, split=False, cupboard=False):
    """A 2.4 m corridor (y 0.2-2.6 m) with rooms A (x 0.5-3.5 m) and B (x 4-7 m) north of it.

    0.05 m cells. Room A's door is wide_door cells, room B's narrow_door cells,
    each through a 0.1 m wall. The far half of each room is unknown, and the
    corridor runs on into unknown space east of x = 9 m. split puts a short
    wall across room B's frontier, making two frontier clusters behind one door.
    cupboard adds a 0.2 m wide recess off the corridor, its unknown end too far
    from any stopping disc for a frontier stand-off.
    """
    w, h = 200, 120
    data = [100]*(w*h)
    def fill(x0, x1, y0, y1, value):
        for y in range(y0, y1):
            for x in range(x0, x1):
                data[y*w+x] = value
    fill(1, 180, 4, 52, 0)
    fill(180, 199, 4, 52, -1)
    for x0, x1, door in ((10, 70, wide_door), (80, 140, narrow_door)):
        fill(x0, x1, 54, 84, 0)
        fill(x0, x1, 84, 114, -1)
        start = (x0+x1)//2-door//2
        fill(start, start+door, 52, 54, 0)
    if split:
        fill(109, 111, 74, 90, 100)
    if cupboard:
        fill(73, 77, 52, 80, 0)
        fill(73, 77, 80, 84, -1)
    return ex.Grid(w, h, .05, tuple(data))


ROBOT = (5.525, 1.025)  # corridor, in front of room B's door (x 4.95-6.05 m)
in_room_a = lambda g: g.y > 2.7 and g.x < 3.6
in_room_b = lambda g: g.y > 2.7 and 3.9 < g.x < 7.1


def care_home(unknown_beyond_x=3.0):
    """The care_home world's walls and furniture at 0.05 m; room interiors past x = 3 m unknown."""
    boxes = collision_boxes()
    r, ox, oy, w, h = .05, -5., -6., 200, 240
    data = []
    for y in range(h):
        for x in range(w):
            x0, y0 = ox+x*r, oy+y*r
            hit = any(b[0] < x0+r and b[1] > x0 and b[2] < y0+r and b[3] > y0 for b in boxes)
            data.append(100 if hit else -1 if x0+r/2 > unknown_beyond_x else 0)
    return ex.Grid(w, h, r, tuple(data), (ox, oy, 0.))


def before_this_change(grid, position, **options):
    """The survey as it was: with no wide set, no goal is narrow and no look-in is made."""
    with mock.patch.object(ex, '_wide_cells', return_value=set()):
        return ex.survey(grid, position, **options)


def old_order(goals):
    return sorted(goals, key=lambda g: (0, g.path_length, g.x, g.y))


class CorridorClassificationTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.grid = corridor_with_rooms()
        cls.view = ex.survey(cls.grid, ROBOT, master=cls.grid, **CUSTOM)

    def test_room_behind_22_cell_door_is_narrow_corridor_and_16_m_door_room_are_wide(self):
        view = self.view
        self.assertTrue(view.start_valid)
        room_b = [g for g in view.goals if in_room_b(g)]
        others = [g for g in view.goals if not in_room_b(g)]
        self.assertTrue(room_b and [g for g in others if in_room_a(g)] and
                        [g for g in others if g.x > 8.])
        self.assertTrue(all(g.narrow and not g.look_in for g in room_b))
        self.assertFalse(any(g.narrow for g in others))

    def test_one_look_in_for_the_narrow_only_cluster_on_the_corridor_side(self):
        look_ins = [g for g in self.view.goals if g.look_in]
        self.assertEqual(len(look_ins), 1)
        look = look_ins[0]
        room_b = [g for g in self.view.goals if in_room_b(g)]
        self.assertFalse(look.narrow)
        self.assertEqual(look.frontier, room_b[0].frontier)
        self.assertLess(look.y, 2.6)                       # corridor side of the wall
        self.assertTrue(4.95-.62 < look.x < 6.05+.62)      # at the door mouth
        self.assertGreater(math.sin(look.yaw), .9)         # faces into the room
        # Inside goal_safe (stopping disc clear in both grids) and route-reachable.
        self.assertTrue(self.grid.clear(look.x, look.y, .62))
        self.assertTrue(0 < look.path_length < min(g.path_length for g in room_b))
        self.assertNotIn(look.pose_key, {g.pose_key for g in self.view.goals if not g.look_in})

    def test_two_clusters_behind_one_door_share_one_look_in(self):
        grid = corridor_with_rooms(split=True)
        view = ex.survey(grid, ROBOT, master=grid, **CUSTOM)
        self.assertEqual(len({g.frontier for g in view.goals if in_room_b(g)}), 2)
        self.assertEqual(len([g for g in view.goals if g.look_in]), 1)

    def test_cluster_with_no_stand_off_gets_a_look_in_once_a_target_is_narrow(self):
        grid = corridor_with_rooms(cupboard=True)
        view = ex.survey(grid, ROBOT, master=grid, **CUSTOM)
        targets = {g.frontier for g in view.goals if not g.look_in}
        look_ins = [g for g in view.goals if g.look_in]
        self.assertEqual(len(look_ins), 2)
        cupboard = [g for g in look_ins if g.frontier not in targets]
        self.assertEqual(len(cupboard), 1)
        self.assertTrue(3.65-.62 < cupboard[0].x < 3.85+.62 and cupboard[0].y < 2.6)
        self.assertTrue(grid.clear(cupboard[0].x, cupboard[0].y, .62))

    def test_at_most_six_look_ins_keeping_the_ones_facing_the_most_frontier(self):
        # Six 1.5 m rooms then one 3 m room, all behind 22-cell doors, along a
        # fully known corridor; the robot stands at its west end.
        widths = (30,)*6+(60,)
        w, h = 8+sum(width+2 for width in widths), 120
        data = [100]*(w*h)
        def fill(x0, x1, y0, y1, value):
            for y in range(y0, y1):
                for x in range(x0, x1):
                    data[y*w+x] = value
        fill(1, w-1, 4, 52, 0)
        doors, x0 = [], 4
        for width in widths:
            fill(x0, x0+width, 54, 84, 0)
            fill(x0, x0+width, 84, 114, -1)
            start = x0+width//2-11
            fill(start, start+22, 52, 54, 0)
            doors.append((start*.05, (start+22)*.05))
            x0 += width+2
        grid = ex.Grid(w, h, .05, tuple(data))
        view = ex.survey(grid, (.8, 1.4), master=grid, **CUSTOM)
        at_door = [[g for g in view.goals if g.look_in and lo-.62 < g.x < hi+.62 and g.y < 2.6]
                   for lo, hi in doors]
        self.assertEqual(sum(map(len, at_door)), 6)
        self.assertEqual([len(found) for found in at_door], [1]*5+[0, 1])

    def test_look_in_never_duplicates_a_frontier_target(self):
        # Send room B's look-in onto a room A target's cell: it must be dropped.
        target = next(g for g in self.view.goals if in_room_a(g))
        cell = self.grid.cell(target.x, target.y)
        real = ex._nearest_wide
        onto_target = lambda *args: {c: (1, cell) for c in real(*args)}
        with mock.patch.object(ex, '_nearest_wide', onto_target):
            view = ex.survey(self.grid, ROBOT, master=self.grid, **CUSTOM)
        self.assertTrue(any(g.narrow for g in view.goals))
        self.assertFalse(any(g.look_in for g in view.goals))

    def test_no_look_in_where_the_robot_already_stands(self):
        look = next(g for g in self.view.goals if g.look_in)
        view = ex.survey(self.grid, (look.x, look.y), master=self.grid, **CUSTOM)
        self.assertTrue(any(g.narrow for g in view.goals))
        self.assertFalse(any(g.look_in for g in view.goals))

    def test_wide_goals_rank_before_narrow_ones_at_any_path_length(self):
        ranked = ex.ExplorationPolicy().ranked_goals(self.view.goals)
        flags = [g.narrow for g in ranked]
        self.assertEqual(flags, sorted(flags))
        shortest_narrow = min(g.path_length for g in ranked if g.narrow)
        self.assertTrue(any(g.path_length > shortest_narrow for g in ranked if not g.narrow))
        self.assertTrue(ranked[0].look_in)  # nearest wide goal here

    def test_nothing_changes_when_no_reachable_cell_fits_the_stopping_disc(self):
        # A 1.15 m dead end: the 0.52 m route disc fits, the 0.62 m stopping disc does not.
        w, h = 120, 40
        data = [100]*(w*h)
        for y in range(8, 31):
            for x in range(1, w-1):
                data[y*w+x] = -1 if x >= 100 else 0
        grid = ex.Grid(w, h, .05, tuple(data))
        view = ex.survey(grid, (1., .975), master=grid, **CUSTOM)
        self.assertTrue(view.start_valid)
        self.assertEqual(view, before_this_change(grid, (1., .975), master=grid, **CUSTOM))
        self.assertFalse(any(g.narrow or g.look_in for g in view.goals))


class TurtleBotUnchangedTests(unittest.TestCase):
    def assert_unchanged(self, grid, position):
        view = ex.survey(grid, position, master=grid, **TURTLEBOT)
        old = before_this_change(grid, position, master=grid, **TURTLEBOT)
        self.assertTrue(view.goals)
        self.assertFalse(any(g.narrow or g.look_in for g in view.goals))
        self.assertEqual(view, old)
        self.assertEqual(ex.ExplorationPolicy().ranked_goals(view.goals), old_order(old.goals))

    def test_turtlebot_goals_and_order_unchanged_with_22_cell_and_16_m_doors(self):
        self.assert_unchanged(corridor_with_rooms(), ROBOT)
        # A cluster with no stand-off at all gets no look-in while nothing is narrow.
        self.assert_unchanged(corridor_with_rooms(cupboard=True), ROBOT)

    def test_care_home_world_turtlebot_unchanged_custom_robot_looks_in_at_each_door(self):
        grid = care_home()
        for start in ((-3.1, -4.0), (0., 0.)):  # nurse station, corridor
            with self.subTest(start=start):
                self.assert_unchanged(grid, start)
                view = ex.survey(grid, start, master=grid, **CUSTOM)
                rooms = [g for g in view.goals if g.x > 1.35]
                self.assertTrue(rooms and all(g.narrow for g in rooms))
                look_ins = sorted((g for g in view.goals if g.look_in), key=lambda g: g.y)
                # One per east room, in the corridor (x < 1.2) at its door (y = -4, 0, 4).
                self.assertEqual(len(look_ins), 3)
                for look, door in zip(look_ins, (-4., 0., 4.)):
                    self.assertTrue(-1.2 < look.x < 1.2 and abs(look.y-door) < .6)
                    self.assertTrue(grid.clear(look.x, look.y, .62))


class AdmissibleTests(unittest.TestCase):
    def goals(self, evidence=''):
        wide = ex.FrontierGoal(3., 1., 0., 5., evidence)
        narrow = ex.FrontierGoal(1., 1., 0., 1., evidence, narrow=True)
        return wide, narrow

    def test_holds_narrow_goals_while_a_wide_goal_cools_down_then_releases_after_attempts(self):
        p = ex.ExplorationPolicy(timeout_s=100, retry_s=3)
        wide, narrow = self.goals()
        view = ex.Survey(10, (narrow, wide), True)
        for attempt, now in enumerate((0, 4, 8)):
            self.assertEqual(p.admissible(view.goals), [wide])
            self.assertEqual(p.choose(view, now, attempt).goal, wide)
            p.finished(wide, False, now)
            if attempt < 2:
                self.assertEqual(p.choose(view, now+1, 10+attempt).status, 'WAIT')  # held
        self.assertEqual(p.pose_attempts[wide.pose_key], 3)
        # Released: the narrow goal now ranks on attempts like any other goal.
        self.assertEqual(p.admissible(view.goals), [narrow, wide])
        self.assertEqual(p.choose(view, 12, 20).goal, narrow)

    def test_releases_narrow_goals_once_the_wide_goal_is_deferred_unchanged(self):
        p = ex.ExplorationPolicy(timeout_s=100, retry_s=3)
        wide, narrow = self.goals('e')
        view = ex.Survey(10, (narrow, wide), True, dual_grid=True)
        self.assertEqual(p.choose(view, 0, 1).goal, wide)
        p.finished(wide, False, 1)
        self.assertEqual(p.choose(view, 1.5, 2).goal, narrow)
        # New evidence at the wide pose reopens it, and it holds again until tried.
        changed = ex.FrontierGoal(3., 1., 0., 5., 'f')
        view = ex.Survey(10, (narrow, changed), True, dual_grid=True)
        self.assertEqual(p.admissible(view.goals), [changed])
        self.assertEqual(p.choose(view, 2, 3).status, 'WAIT')
        self.assertEqual(p.choose(view, 4, 4).goal, changed)

    def test_region_out_of_attempts_holds_nothing_even_at_a_new_pose(self):
        # Evidence churn makes a fresh pose in a region already tried max_attempts times.
        p = ex.ExplorationPolicy()
        wide, narrow = self.goals()
        p.attempts[wide.key] = 2
        self.assertEqual(p.admissible([narrow, wide]), [wide])
        p.attempts[wide.key] = 3
        self.assertEqual(p.pose_attempts.get(wide.pose_key, 0), 0)
        self.assertEqual(p.admissible([narrow, wide]), [narrow, wide])

    def test_wide_goal_recreated_in_an_exhausted_region_cannot_starve_narrow_goals(self):
        # Review case: a look-in that moves one cell per survey inside a region
        # already tried max_attempts times kept winning every choice.
        p = ex.ExplorationPolicy(timeout_s=1000, retry_s=3)
        narrow = ex.FrontierGoal(1., 1., 0., 1., narrow=True)
        chosen = []
        for step in range(6):
            fresh = ex.FrontierGoal(3. + .05*(step % 3), 1., 0., 5., look_in=True)  # same 0.5 m region
            outcome = p.choose(ex.Survey(10, (fresh, narrow), True), 10.*step, step)
            if outcome.goal is None:
                continue
            chosen.append(outcome.goal)
            p.finished(outcome.goal, False, 10.*step)
        self.assertIn(narrow, chosen)
        self.assertLessEqual(sum(g.look_in for g in chosen), p.max_attempts)

    def test_sensed_or_skipped_wide_goals_hold_nothing(self):
        p = ex.ExplorationPolicy()
        wide, narrow = self.goals()
        sensed = ex.FrontierGoal(3., 1., 0., 5., sensing_evidence='s')
        p.sensed.add('s')
        # Nothing holds, so the shorter narrow path ranks first, as before this change.
        self.assertEqual(p.admissible([narrow, sensed]), [narrow, sensed])
        self.assertEqual(p.admissible([narrow, wide], skip=lambda g: g is wide), [narrow, wide])
        self.assertEqual(p.admissible([narrow]), [narrow])


def ready(value):
    future = Future()
    future.set_result(value)
    return future


class Check:
    def __init__(self, accepted):
        self.accepted = accepted

    def service_is_ready(self):
        return True

    def call_async(self, request):
        ok = self.accepted or request.path is None
        return ready(S(valid=True, accepted=ok, reason='' if ok else 'remaining path clearance',
                       epoch='epoch', episode=1, stamp=10., odom_stamp=10., remaining=.5,
                       path=S(poses=[1, 2])))


class Planner:
    def __init__(self):
        self.calls = []

    def server_is_ready(self):
        return True

    def send_goal_async(self, goal):
        self.calls.append(goal)
        return ready(S(accepted=True, get_result_async=lambda: ready(
            S(status=4, result=S(error_code=0, path=S(poses=[1, 2]))))))


class PreflightOrderTests(unittest.TestCase):
    def run_gate(self, accepted, policy, view, now=10.):
        planner = Planner()
        gate = CandidatePreflight(Check(accepted), lambda path=None: S(path=path), planner,
                                  lambda g: g, lambda: None, lambda *a: None)
        for i in range(40):
            result = gate.filter(view, 'context', policy, now, i/100)
            if result is not None:
                return result, planner.calls
        self.fail('preflight did not settle')

    def test_wide_goal_is_checked_first_and_narrow_goal_follows_its_rejection(self):
        wide = ex.FrontierGoal(3., 1., 0., 5., 'w', start_evidence='s')
        narrow = ex.FrontierGoal(1., 1., 0., 1., 'n', start_evidence='s', narrow=True)
        view = ex.Survey(10, (narrow, wide), True, True)
        result, calls = self.run_gate(True, ex.ExplorationPolicy(), view)
        self.assertEqual((calls, result.goals), ([wide], (wide,)))
        result, calls = self.run_gate(False, ex.ExplorationPolicy(), view)
        self.assertEqual((calls, result.goals), ([wide, narrow], ()))

    def test_wide_goal_cooling_down_holds_narrow_goal_out_of_preflight(self):
        wide = ex.FrontierGoal(3., 1., 0., 5., 'w', start_evidence='s')
        narrow = ex.FrontierGoal(1., 1., 0., 1., 'n', start_evidence='s', narrow=True)
        policy = ex.ExplorationPolicy()
        policy.eligible[wide.pose_key] = 20.
        result, calls = self.run_gate(True, policy, ex.Survey(10, (narrow, wide), True, True))
        self.assertEqual((calls, result.goals), ([], ()))
        self.assertTrue(result.held)  # tells choose() this is a hold, not "nothing passes"
        # Without a narrow goal, or once the wide goal is rejected here, nothing is held.
        result, _ = self.run_gate(True, policy, ex.Survey(10, (wide,), True, True))
        self.assertFalse(result.held)

    def test_hold_does_not_run_down_the_partial_window(self):
        # Review case: a wide goal W fails at t=10 and cools until 25 while a room
        # goal N waits. The hold used to start choose()'s 15 s PARTIAL timer, so N
        # got one preflight context after the hold and the mission ended PARTIAL.
        policy = ex.ExplorationPolicy(timeout_s=1000, retry_s=15)
        wide = ex.FrontierGoal(3., 1., 0., 5., 'w', start_evidence='s')
        policy.finished(wide, False, 10.)
        for now in range(11, 26):
            choice = policy.choose(ex.Survey(10, (), True, True, held=True), float(now), now)
            self.assertEqual(choice.status, 'WAIT')
        self.assertIsNone(policy.deferred_since)
        # Hold over, N rejected in this context: the 15 s window only starts now.
        for now in range(26, 41):
            self.assertEqual(policy.choose(ex.Survey(10, (), True, True), float(now), now).status, 'WAIT')
        self.assertEqual(policy.choose(ex.Survey(10, (), True, True), 41., 41).status, 'PARTIAL')


class RecordedRun3LookInTests(unittest.TestCase):
    """nur-exploration-handover run3 snap-00450: custom robot, 8 m lidar, robot in the corridor."""
    @classmethod
    def setUpClass(cls):
        fixture = json.loads(gzip.decompress(
            (ROOT/'tests/fixtures/corridor_look_in_run3.json.gz').read_bytes()))
        def grid(g):
            values = tuple(v for value, count in g['data_runs'] for v in [value]*count)
            return ex.Grid(g['width'], g['height'], g['resolution'], values, tuple(g['origin']))
        cls.slam, cls.master = grid(fixture['slam']), grid(fixture['master'])
        cls.robot = tuple(fixture['robot'])
        cls.view = ex.survey(cls.slam, cls.robot, master=cls.master, **CUSTOM)
        cls.look_ins = [g for g in cls.view.goals if g.look_in]

    def test_rooms_are_narrow_and_look_ins_stand_at_the_door_mouths(self):
        regular = [g for g in self.view.goals if not g.look_in]
        self.assertEqual((sum(not g.narrow for g in regular), sum(g.narrow for g in regular)), (32, 64))
        self.assertLessEqual(len(self.look_ins), 6)
        for a in self.look_ins:
            self.assertFalse(a.narrow)
            self.assertTrue(self.slam.clear(a.x, a.y, .62) and self.master.clear(a.x, a.y, .62))
            for b in self.look_ins:
                self.assertTrue(a is b or math.dist((a.x, a.y), (b.x, b.y)) >= .5)
        for door in ((3.6, 8.0), (3.6, 3.6), (3.6, 0.6)):  # rooms 3, 2 and 1
            with self.subTest(door=door):
                self.assertTrue(any(math.dist((g.x, g.y), door) <= 1. for g in self.look_ins))

    def test_lattice_paths_to_the_look_ins_pass_the_unchanged_clearance_check(self):
        # 4-connected paths over SLAM cell centres 0.52 m clear in both grids, then the
        # native validate_planning_path with the custom robot's 0.42/0.1/0.2/0.5 values.
        safe = self.slam.cells_clear_in(self.master, .52, self.slam.eroded_cells(.52))
        start = self.slam.cell(*self.robot)
        previous, queue = {start: None}, deque([start])
        while queue:
            here = queue.popleft()
            for other in self.slam.neighbours(here):
                if other in safe and other not in previous:
                    previous[other] = here
                    queue.append(other)
        paths = []
        for goal in self.look_ins:
            cell = self.slam.cell(goal.x, goal.y)
            self.assertIn(cell, previous)
            cells = []
            while cell is not None:
                cells.append(cell)
                cell = previous[cell]
            paths.append([self.slam.world(*c) for c in reversed(cells)])
        parts = []
        for g in (self.slam, self.master):
            parts.extend([g.width, g.height, repr(g.resolution), *map(repr, g.origin), *g.data])
        parts.extend([*map(repr, self.robot), len(paths)])
        for path in paths:
            parts.append(len(path))
            parts.extend(repr(v) for point in path for v in point)
        with tempfile.TemporaryDirectory() as folder:
            exe, data = Path(folder)/'check', Path(folder)/'paths.txt'
            r = subprocess.run(['c++', '-std=c++17', '-O2', '-I',
                                str(ROOT/'ros2_ws/src/carehome_navigation/include'),
                                str(ROOT/'tests/look_in_path_check.cpp'), '-o', str(exe)],
                               capture_output=True, text=True)
            self.assertEqual(r.returncode, 0, r.stderr)
            data.write_text(' '.join(map(str, parts)))
            r = subprocess.run([str(exe), str(data)], capture_output=True, text=True, timeout=30)
            self.assertEqual(r.returncode, 0, r.stdout+r.stderr)
        self.assertEqual(r.stdout.count('passes'), len(self.look_ins))



class PerRobotSwitchTests(unittest.TestCase):
    """Corridor first is on for the custom robot only; off, the survey is as before."""

    @classmethod
    def setUpClass(cls):
        cls.root = Path(__file__).resolve().parents[1]
        simulation = str(cls.root / 'ros2_ws/src/carehome_simulation')
        if simulation not in sys.path:
            sys.path.insert(0, simulation)

    def test_robot_list_and_launch_turn_it_on_for_the_custom_robot_only(self):
        from carehome_simulation import robots
        self.assertIs(robots.robot_profile('carehome_delivery_robot').get('exploration_corridor_first'), True)
        self.assertFalse(robots.robot_profile('turtlebot3_burger').get('exploration_corridor_first', False))
        launch = (self.root / 'ros2_ws/src/carehome_navigation/launch/mission.launch.py').read_text()
        self.assertIn("'corridor_first': bool(robot.get('exploration_corridor_first', False))", launch)
        node = (self.root / 'ros2_ws/src/carehome_navigation/carehome_navigation/mission_node.py').read_text()
        self.assertIn("self.declare_parameter('corridor_first', False)", node)
        self.assertEqual(node.count('corridor_first=self.corridor_first'), 2)  # both survey calls

    def test_switch_off_gives_the_survey_without_corridor_first(self):
        grid = corridor_with_rooms()
        off = ex.survey(grid, ROBOT, master=grid, **dict(CUSTOM, corridor_first=False))
        self.assertEqual(off, before_this_change(grid, ROBOT, master=grid, **CUSTOM))
        self.assertFalse(any(g.narrow or g.look_in for g in off.goals))
        on = ex.survey(grid, ROBOT, master=grid, **CUSTOM)
        self.assertTrue(any(g.narrow for g in on.goals) and any(g.look_in for g in on.goals))

    def test_robot_list_rejects_a_non_boolean_switch(self):
        from carehome_simulation import robots
        data = json.loads((self.root / 'ros2_ws/src/carehome_simulation/config/robots.json').read_text())
        data['robots']['turtlebot3_burger']['exploration_corridor_first'] = 'yes'
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / 'robots.json'
            path.write_text(json.dumps(data))
            with self.assertRaisesRegex(ValueError, 'exploration_corridor_first'):
                robots.load_robots(path)

if __name__ == '__main__':
    unittest.main()
