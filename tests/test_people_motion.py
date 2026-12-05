"""S2 walking people: paths, the wait rule, the world, the launch and the runner check."""
import importlib.util
import json
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace
import unittest
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'ros2_ws/src/carehome_task_manager'))
sys.path.insert(0, str(ROOT))
from carehome_task_manager.people_motion import (PERSON_RADIUS, WALKERS, Walker, heading_at,
                                                 position_at, robot_in_the_way)
from experiments.ros_pair import check_people

CORRIDOR_HALF_WIDTH = 1.2
ROBOT_RADIUS = 0.39      # custom robot, circumscribed
WORLD = ROOT / 'ros2_ws/src/carehome_simulation/worlds/care_home_people.sdf'
NAV = ROOT / 'ros2_ws/src/carehome_navigation'
LAUNCHES = [NAV / 'launch/delivery_navigation.launch.py', NAV / 'launch/mission.launch.py']
HELPER = NAV / 'carehome_navigation/people_launch.py'


class PositionTest(unittest.TestCase):
    def setUp(self):
        self.walker = Walker('p', -0.5, -5.0, 5.0, 0.4)

    def test_starts_at_y_start(self):
        self.assertEqual(position_at(self.walker, 0), (-0.5, -5.0))

    def test_reaches_the_end_then_comes_back(self):
        self.assertAlmostEqual(position_at(self.walker, 25)[1], 5.0)
        self.assertAlmostEqual(position_at(self.walker, 50)[1], -5.0)
        self.assertAlmostEqual(position_at(self.walker, 12.5)[1], 0.0)

    def test_heading_follows_the_path(self):
        self.assertEqual(heading_at(self.walker, 10), 1)
        self.assertEqual(heading_at(self.walker, 30), -1)
        self.assertEqual(heading_at(WALKERS[1], 0), -1)

    def test_people_stay_inside_the_corridor(self):
        for walker in WALKERS:
            for tenth in range(0, 1200):
                x, y = position_at(walker, tenth / 10)
                self.assertLessEqual(abs(x) + PERSON_RADIUS, CORRIDOR_HALF_WIDTH)
                self.assertLessEqual(abs(y), 6.0)

    def test_standing_walker_does_not_move(self):
        still = Walker('s', 0.0, 1.0, 1.0, 0.4)
        self.assertEqual(position_at(still, 30), (0.0, 1.0))
        self.assertFalse(robot_in_the_way(still, 30, (0.0, 1.5), ROBOT_RADIUS))


class WaitRuleTest(unittest.TestCase):
    walker = Walker('p', -0.5, -5.0, 5.0, 0.4)   # at t=0: (-0.5, -5.0), walking towards +y

    def test_waits_for_a_robot_just_ahead_in_its_lane(self):
        self.assertTrue(robot_in_the_way(self.walker, 0, (-0.5, -4.2), ROBOT_RADIUS))
        self.assertTrue(robot_in_the_way(self.walker, 0, (-0.1, -4.5), ROBOT_RADIUS))

    def test_keeps_walking_when_the_robot_is_behind_beside_or_far(self):
        self.assertFalse(robot_in_the_way(self.walker, 0, (-0.5, -5.8), ROBOT_RADIUS))   # behind
        self.assertFalse(robot_in_the_way(self.walker, 0, (0.6, -4.5), ROBOT_RADIUS))    # other lane
        self.assertFalse(robot_in_the_way(self.walker, 0, (-0.5, -2.0), ROBOT_RADIUS))   # 3 m ahead
        self.assertFalse(robot_in_the_way(self.walker, 0, None, ROBOT_RADIUS))           # no pose yet

    def test_direction_matters_on_the_way_back(self):
        t = 30.0                                     # walking back towards -y
        x, y = position_at(self.walker, t)
        self.assertTrue(robot_in_the_way(self.walker, t, (x, y - 0.8), ROBOT_RADIUS))
        self.assertFalse(robot_in_the_way(self.walker, t, (x, y + 0.8), ROBOT_RADIUS))


class WorldAndLaunchTest(unittest.TestCase):
    def test_people_are_visible_but_cannot_shove_the_robot(self):
        world = ET.parse(WORLD).getroot().find('world')
        self.assertEqual(world.get('name'), 'carehome')
        for walker in WALKERS:
            model = world.find(f"model[@name='{walker.name}']")
            self.assertIsNotNone(model, walker.name)
            self.assertEqual(len(model.findall('.//visual')), 1)
            self.assertEqual(model.findall('.//collision'), [])
            radius = float(model.find('.//visual//cylinder/radius').text)
            self.assertEqual(radius, PERSON_RADIUS)
            x, y, *_ = map(float, model.find('pose').text.split())
            for placed, walked in zip((x, y), position_at(walker, 0)):
                self.assertAlmostEqual(placed, walked)

    def test_launches_start_the_walker_only_for_the_people_world(self):
        for launch in LAUNCHES:
            text = launch.read_text()
            with self.subTest(launch=launch.name):
                self.assertIn("from carehome_navigation.people_launch import people_walker", text)
                self.assertIn("OpaqueFunction(function=people_walker)", text)
                self.assertIn("'care_home_people'", text)
        helper = HELPER.read_text()
        self.assertIn("PEOPLE_WORLD = 'care_home_people'", helper)
        self.assertIn("!= PEOPLE_WORLD", helper)
        self.assertIn("executable='people_walker'", helper)
        self.assertIn("'use_sim_time': True", helper)
        self.assertIn("people.json", helper)


class RunnerCheckTest(unittest.TestCase):
    def summary(self, **changes):
        summary = dict(run_id='run-1', walking_since_run_s=20.0, updates_while_walking=1000,
                       failed_while_walking=0, last_error=None, closest_centre_m=1.2)
        summary.update(changes)
        return summary

    def test_runner_loads_s2_with_the_people_world(self):
        from experiments.scenario_input import load
        data, requests = load('s2')
        self.assertEqual(data['world'], 'care_home_people')
        self.assertEqual([r.destination_id for r in sorted(requests, key=lambda r: -r.priority)],
                         ['room_2', 'room_1', 'room_3'])

    def test_accepts_people_that_walked(self):
        self.assertEqual(check_people(self.summary(failed_while_walking=10), 'run-1')['closest_centre_m'], 1.2)

    def test_rejects_people_that_did_not_walk_or_kept_failing(self):
        for bad in (None, self.summary(run_id='other'), self.summary(walking_since_run_s=None),
                    self.summary(failed_while_walking=11)):
            with self.assertRaises(RuntimeError):
                check_people(bad, 'run-1')


@unittest.skipUnless(importlib.util.find_spec('rclpy') and importlib.util.find_spec('gz.msgs10')
                     and importlib.util.find_spec('carehome_interfaces'), 'requires a built Jazzy overlay')
class WalkerNodeTest(unittest.TestCase):
    """The walker with a fake Gazebo connection and a hand-driven run clock."""

    @classmethod
    def setUpClass(cls):
        import rclpy
        cls.rclpy = rclpy
        rclpy.init(args=['--ros-args', '-p', 'use_sim_time:=true'])

    @classmethod
    def tearDownClass(cls):
        cls.rclpy.shutdown()

    def setUp(self):
        from carehome_task_manager.people_walker import PeopleWalker
        self.folder = tempfile.TemporaryDirectory()
        self.addCleanup(self.folder.cleanup)
        self.node = PeopleWalker()
        self.addCleanup(self.node.destroy_node)
        self.node.summary_file = Path(self.folder.name) / 'people.json'
        self.sent, self.answer = [], True
        self.node.gz = SimpleNamespace(request=self.fake_request)
        self.now = 0.0
        self.node.run_now = lambda: self.now

    def fake_request(self, service, request, request_type, reply_type, timeout):
        self.sent.append((service, {p.name: (p.position.x, p.position.y, p.position.z) for p in request.pose}))
        return self.answer, SimpleNamespace(data=self.answer)

    def grant(self, at):
        self.node._on_ownership(SimpleNamespace(run_id='run-1', ready=True, ownership_id='g1', timestamp=at))
        self.node._on_event(SimpleNamespace(source='task_manager', event_type='ownership_changed',
                                            run_id='run-1', timestamp=at,
                                            details_json=json.dumps({'ready': True, 'ownership_id': 'g1'})))

    def tick_until(self, t):
        while self.now < t - 1e-9:
            self.now = round(self.now + 0.1, 6)
            self.node._tick()

    def test_people_wait_for_the_grant_then_walk_on_run_time(self):
        self.node._tick()
        self.assertEqual(self.sent[-1][0], '/world/carehome/set_pose_vector')
        self.assertEqual(self.sent[-1][1]['person_1'], (-0.5, -5.0, 0.85))
        self.node._on_ownership(SimpleNamespace(run_id='run-1', ready=False, ownership_id='', timestamp=0.0))
        self.tick_until(5.0)
        self.assertEqual(self.sent[-1][1]['person_1'][1], -5.0)
        self.grant(5.0)
        self.tick_until(15.0)
        self.assertAlmostEqual(self.sent[-1][1]['person_1'][1], -5.0 + 0.4 * 10.0, places=6)
        self.node.write_summary()
        summary = json.loads(self.node.summary_file.read_text())
        self.assertEqual((summary['placed'], summary['walking_since_run_s'], summary['failed_while_walking']),
                         (True, 5.0, 0))

    def test_a_person_waits_for_the_robot_and_the_closest_distance_is_kept(self):
        self.grant(0.0)
        self.node.robot = (-0.5, -4.3)               # just ahead of person_1
        self.tick_until(5.0)
        self.assertEqual(self.sent[-1][1]['person_1'][1], -5.0)
        self.node.robot = (2.0, -4.3)                # robot moves off into a room
        self.tick_until(10.0)
        self.assertGreater(self.sent[-1][1]['person_1'][1], -5.0)
        summary = self.node.summary()
        self.assertEqual(summary['waits'], 1)
        self.assertAlmostEqual(summary['waited_s'], 5.0, delta=0.15)
        self.assertAlmostEqual(summary['closest_centre_m'], 0.7, places=3)
        self.assertEqual(summary['closest_person'], 'person_1')

    def test_failed_updates_are_counted_not_hidden(self):
        self.answer = False
        self.grant(0.0)
        self.tick_until(1.0)
        summary = self.node.summary()
        self.assertFalse(summary['placed'])
        self.assertEqual(summary['failed_while_walking'], summary['updates_while_walking'])
        self.assertGreater(summary['failed_while_walking'], 0)


if __name__ == '__main__':
    unittest.main()
