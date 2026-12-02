"""Doorway look-first NavigateToPose tree and its launch option (no ROS needed)."""
import json
import math
from pathlib import Path
import sys
import unittest
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
NAV = ROOT / 'ros2_ws/src/carehome_navigation'
SIM = ROOT / 'ros2_ws/src/carehome_simulation'
sys.path.insert(0, str(SIM))
from carehome_simulation import robots
from tests.test_care_home_layout import collision_boxes, occupied

TREE = NAV / 'config/behavior_trees/doorway_look_first.xml'
SPAWN = (-3.1, -4.0)                    # map = world - spawn
CORRIDOR_X = (-1.2, 1.2)                # world, clear corridor between the two walls
RESIDENT_WALL_X = 1.2                   # world, corridor face of the resident-room wall
LIDAR_CLEARING_RANGE = 2.4              # global costmap raytrace_max_range


def pose(text):
    stamp, frame, x, y, z, qx, qy, qz, qw = text.split(';')
    return frame, float(x), float(y), float(qz), float(qw)


class LookFirstTreeTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.root = ET.parse(TREE).getroot()
        cls.main = cls.root.find("BehaviorTree[@ID='MainTree']")
        cls.rooms = json.loads((NAV / 'config/carehome_destinations.json').read_text())['destinations']
        cls.sequence = cls.main[0]
        cls.approach = cls.sequence[0]

    def branches(self):
        return [b for b in self.approach if b.get('name', '').endswith('Doorway')]

    def test_tree_is_the_look_leg_followed_by_navigation(self):
        self.assertEqual(self.root.get('BTCPP_format'), '4')
        self.assertEqual(self.sequence.tag, 'Sequence')
        self.assertEqual(self.approach.tag, 'Fallback')
        self.assertEqual(self.sequence[1].tag, 'RecoveryNode')
        self.assertEqual(self.sequence[1].get('name'), 'NavigateRecovery')
        # The navigation part replans toward the real goal, with Nav2's usual recoveries.
        goals = [n.get('goal') for n in self.sequence[1].iter('ComputePathToPose')]
        self.assertEqual(goals, ['{goal}'])
        self.assertEqual(len(list(self.sequence[1].iter('FollowPath'))), 1)
        for recovery in ('Spin', 'Wait', 'BackUp', 'ClearEntireCostmap'):
            self.assertTrue(list(self.sequence[1].iter(recovery)), recovery)

    def test_already_close_is_checked_first_and_skips_the_leg(self):
        first = self.approach[0]
        self.assertEqual(first.get('name'), 'AlreadyClose')
        get_pose, near = first
        self.assertEqual(get_pose.tag, 'GetCurrentPose')
        self.assertEqual(get_pose.get('robot_base_frame'), 'base_footprint')
        self.assertEqual(near.tag, 'ArePosesNear')
        self.assertEqual((near.get('ref_pose'), near.get('target_pose')), ('{robot_pose}', '{goal}'))
        # Must exceed the detector's near_m (2.5 m), or a robot inside a room would back out.
        self.assertGreater(float(near.get('tolerance')), 2.5)

    def test_unknown_goals_skip_the_leg(self):
        self.assertEqual(self.approach[-1].tag, 'AlwaysSuccess')

    def test_one_branch_per_fixture_room_and_it_matches_the_goal(self):
        targets = {}
        for branch in self.branches():
            near = branch.find('ArePosesNear')
            self.assertEqual(near.get('ref_pose'), '{goal}')
            frame, x, y, _, _ = pose(near.get('target_pose'))
            self.assertEqual(frame, 'map')
            targets[(x, y)] = branch
            self.assertLessEqual(float(near.get('tolerance')), 0.5)
        expected = {(room['x'], room['y']) for room in self.rooms.values()}
        self.assertEqual(set(targets), expected)

    def test_a_failed_look_never_aborts_the_goal(self):
        for branch in self.branches():
            self.assertEqual(branch[1].tag, 'ForceSuccess', branch.get('name'))
            look = branch[1][0]
            self.assertEqual(look[-1].tag, 'Wait')
            self.assertGreaterEqual(float(look[-1].get('wait_duration')), 1.0)

    def test_look_points_face_each_door_from_the_corridor(self):
        robot = robots.robot_profile('carehome_delivery_robot')
        boxes = collision_boxes()
        for branch in self.branches():
            goal = pose(branch.find('ArePosesNear').get('target_pose'))
            look = pose(next(branch.iter('ComputePathToPose')).get('goal'))
            world = (look[1] + SPAWN[0], look[2] + SPAWN[1])
            self.assertEqual(look[2], goal[2], 'level with the door')
            self.assertTrue(CORRIDOR_X[0] < world[0] < CORRIDOR_X[1], world)
            # The whole doorway must be inside the global costmap's clearing range.
            self.assertLess(RESIDENT_WALL_X + 0.35 - world[0], LIDAR_CLEARING_RANGE - 0.5)
            # The robot can stand and turn there.
            self.assertFalse(occupied(boxes, *world, radius=robots.circumscribed_radius(robot) + 0.1))
            # It faces the room (yaw 0 points from the corridor into the rooms).
            self.assertAlmostEqual(2 * math.atan2(look[3], look[4]), 0.0)

    def test_the_look_leg_writes_the_shared_path(self):
        # NavigateToPose feedback (distance remaining, used by the blockage detector)
        # reads {path}; the look leg must not leave it stale.
        for branch in self.branches():
            self.assertEqual(next(branch.iter('ComputePathToPose')).get('path'), '{path}')
            self.assertEqual(next(branch.iter('FollowPath')).get('path'), '{path}')


class LookFirstLaunchTests(unittest.TestCase):
    def read(self, name):
        return (NAV / 'launch' / name).read_text()

    def test_option_is_off_by_default_in_both_launch_files(self):
        for name in ('navigation.launch.py', 'delivery_navigation.launch.py'):
            text = self.read(name)
            self.assertRegex(text, r"DeclareLaunchArgument\('doorway_look_first', default_value='false'")

    def test_delivery_launch_passes_it_to_navigation(self):
        self.assertIn("'doorway_look_first': arg('doorway_look_first')",
                      self.read('delivery_navigation.launch.py'))

    def test_only_the_navigator_gets_the_tree_and_only_when_asked(self):
        text = self.read('navigation.launch.py')
        self.assertIn("LaunchConfiguration('doorway_look_first', default='false')", text)
        self.assertIn("'default_nav_to_pose_bt_xml'", text)
        self.assertIn("config/behavior_trees/doorway_look_first.xml", text)
        self.assertIn("bt_override if executable == 'bt_navigator' else {}", text)
        self.assertIn('if look_first else {}', text)

    def test_mission_and_exploration_are_unchanged(self):
        mission = self.read('mission.launch.py')
        self.assertNotIn('doorway_look_first', mission)

    def test_tree_is_installed(self):
        cmake = (NAV / 'CMakeLists.txt').read_text()
        self.assertRegex(cmake, r'install\(DIRECTORY[^)]*\bconfig\b')

    def test_blockage_script_can_pass_the_option(self):
        script = (ROOT / 'simulation/verify_delivery_blockage.sh').read_text()
        self.assertIn('${EXTRA_LAUNCH_ARGS:-}', script)


if __name__ == '__main__':
    unittest.main()
