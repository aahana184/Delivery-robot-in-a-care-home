"""Custom delivery robot: model, robot selection and per-robot Nav2 settings (no ROS needed)."""
import math
import os
from pathlib import Path
import sys
import tempfile
import unittest
from unittest import mock
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
SIM = ROOT / 'ros2_ws/src/carehome_simulation'
NAV = ROOT / 'ros2_ws/src/carehome_navigation'
sys.path.insert(0, str(SIM))
sys.path.insert(0, str(NAV))
from carehome_simulation import robots
from tests.test_care_home_layout import collision_boxes, occupied
from carehome_navigation.room_goal import (body_clearance_to_box, clearance_to_box,
                                           footprint_clearance_to_box)

try:
    import yaml
    from carehome_navigation.robot_params import merged, nav2_params_for, nav2_params_text
except ImportError:  # host Python without PyYAML; the container has it
    yaml = None

CUSTOM = 'carehome_delivery_robot'
BURGER = 'turtlebot3_burger'
WORLDS = sorted((SIM / 'worlds').glob('*.sdf'))
DOOR_WIDTH = 1.2          # resident room doors, the narrowest opening on every route
BOX = {'x_min': 1.0, 'x_max': 1.55, 'y_min': -0.65, 'y_max': 0.65}   # doorway trolley


def numbers(text):
    return [float(v) for v in text.split()]


class RobotListTests(unittest.TestCase):
    def test_custom_robot_is_the_default_and_the_turtlebot_stays_available(self):
        with mock.patch.dict(os.environ, {}, clear=False):
            os.environ.pop(robots.ROBOT_ENV, None)
            self.assertEqual(robots.default_robot(), CUSTOM)
        self.assertEqual(robots.robot_names(), [CUSTOM, BURGER])

    def test_environment_variable_selects_the_robot_and_rejects_unknown_names(self):
        with mock.patch.dict(os.environ, {robots.ROBOT_ENV: BURGER}):
            self.assertEqual(robots.default_robot(), BURGER)
            self.assertEqual(robots.robot_profile()['name'], BURGER)
        with mock.patch.dict(os.environ, {robots.ROBOT_ENV: 'roomba'}):
            with self.assertRaises(ValueError):
                robots.default_robot()
        with self.assertRaises(ValueError):
            robots.robot_profile('roomba')

    def test_proposal_dimensions(self):
        robot = robots.robot_profile(CUSTOM)
        xs = [x for x, _ in robot['footprint_m']]
        ys = [y for _, y in robot['footprint_m']]
        self.assertAlmostEqual(max(xs) - min(xs), 0.60)
        self.assertAlmostEqual(max(ys) - min(ys), 0.50)
        self.assertAlmostEqual(robot['height_m'], 1.10)
        self.assertAlmostEqual(robots.inscribed_radius(robot), 0.25)
        self.assertAlmostEqual(robots.circumscribed_radius(robot), math.hypot(0.30, 0.25))
        self.assertAlmostEqual(robots.circumscribed_radius(robots.robot_profile(BURGER)), 0.11)

    def test_robot_can_turn_on_the_spot_inside_a_room_doorway(self):
        robot = robots.robot_profile(CUSTOM)
        self.assertLess(2 * robots.circumscribed_radius(robot), DOOR_WIDTH - 0.3)

    def test_a_profile_needs_exactly_one_shape(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / 'robots.json'
            path.write_text('{"default_robot": "a", "mission_default_robot": "a", "robots": '
                            '{"a": {"radius_m": 0.1, "footprint_m": [[1, 1], [1, -1], [-1, -1]]}}}')
            with self.assertRaisesRegex(ValueError, 'exactly one'):
                robots.load_robots(path)
            for default, mission in (('b', 'a'), ('a', 'b')):
                path.write_text('{"default_robot": "%s", "mission_default_robot": "%s", '
                                '"robots": {"a": {"radius_m": 0.1}}}' % (default, mission))
                with self.assertRaisesRegex(ValueError, 'not a listed robot'):
                    robots.load_robots(path)
            path.write_text('{"default_robot": "a", "mission_default_robot": "a", '
                            '"robots": {"a": {"radius_m": 0.1}}}')
            self.assertEqual(robots.robot_names(path), ['a'])


class CareHomeFitTests(unittest.TestCase):
    """The care home is wide enough for the custom robot, turning circle included."""

    def setUp(self):
        self.radius = robots.circumscribed_radius(robots.robot_profile(CUSTOM))

    def reachable(self, boxes, radius):
        start, seen, queue = (-31, -40), {(-31, -40)}, [(-31, -40)]
        while queue:
            x, y = queue.pop()
            for cell in ((x-1, y), (x+1, y), (x, y-1), (x, y+1)):
                if (cell not in seen and -48 <= cell[0] <= 48 and -58 <= cell[1] <= 58
                        and not occupied(boxes, cell[0]/10, cell[1]/10, radius)):
                    seen.add(cell)
                    queue.append(cell)
        return seen

    def test_every_room_and_the_kitchen_are_reachable_with_the_turning_circle(self):
        seen = self.reachable(collision_boxes(), self.radius + 0.1)
        for cell in ((25, -40), (25, 0), (25, 40), (-31, 40)):
            self.assertIn(cell, seen)

    def test_trolley_still_blocks_only_room_two(self):
        seen = self.reachable(collision_boxes(blocked=True), self.radius)
        self.assertNotIn((25, 0), seen)
        for cell in ((25, -40), (25, 40), (-31, 40), (0, 0)):
            self.assertIn(cell, seen)

    def test_robot_can_turn_in_every_doorway_at_the_start_and_at_each_room_goal(self):
        boxes = collision_boxes()
        for y in (-4, 0, 4):
            for x in (0, 0.8, 1.275, 1.8, 2.5):
                self.assertFalse(occupied(boxes, x, y, self.radius + 0.15), (x, y))
        self.assertFalse(occupied(boxes, -3.1, -4, self.radius + 0.5))

    def test_exploration_disc_covers_the_turning_circle_and_fits_a_room_door(self):
        for name in (CUSTOM, BURGER):
            robot = robots.robot_profile(name)
            disc = robot['exploration_clearance_m']
            self.assertGreaterEqual(disc, robots.circumscribed_radius(robot), name)
            self.assertLess(2 * disc, DOOR_WIDTH, name)


class RobotAwareChecksTests(unittest.TestCase):
    """Check scripts take body-dependent numbers from the robot list, not from one robot."""

    def test_turtlebot_thresholds_are_the_ones_the_checks_always_used(self):
        burger = robots.robot_profile(BURGER)
        drive, turn = robots.motion_interlocks(burger)
        self.assertAlmostEqual(drive, 0.55)
        self.assertAlmostEqual(turn, 0.35)
        nearest, farthest = robots.contact_window(burger, 1.2)
        self.assertAlmostEqual(nearest, 1.2 - 0.14, places=2)
        self.assertAlmostEqual(farthest, 1.2 + 0.01, places=2)
        # The Burger's LiDAR is 32 mm behind base_footprint, whichever way it faces.
        for heading in (0.0, 1.0, math.pi, -2.2):
            x, y = robots.lidar_origin(burger, 2.0, -1.0, heading)
            self.assertAlmostEqual(x, 2.0 - .032 * math.cos(heading))
            self.assertAlmostEqual(y, -1.0 - .032 * math.sin(heading))

    def test_custom_robot_gets_distances_that_cover_its_body(self):
        robot = robots.robot_profile(CUSTOM)
        self.assertAlmostEqual(robots.front_extent(robot), 0.30)
        self.assertAlmostEqual(robots.reach_from_lidar(robot), robots.circumscribed_radius(robot))
        drive, turn = robots.motion_interlocks(robot)
        self.assertAlmostEqual(drive, 0.30 + 0.48)
        self.assertAlmostEqual(turn, robots.circumscribed_radius(robot) + 0.208)
        self.assertEqual(robots.lidar_origin(robot, 2.0, -1.0, 0.7), (2.0, -1.0))
        # Resting against the wall at x = 1.2 the centre is one half-length short of it.
        nearest, farthest = robots.contact_window(robot, 1.2)
        self.assertTrue(nearest < 0.9 < farthest)
        self.assertFalse(nearest < 1.16 < farthest)       # where the Burger's centre would stop

    def test_scripts_use_the_shared_numbers(self):
        layout = (ROOT / 'simulation/check_care_home.py').read_text()
        for fixed in ('.032*math.cos', 'surface_x-.14', 'z: 0.02'):
            self.assertNotIn(fixed, layout)
        for shared in ('lidar_origin(self.robot', 'contact_window(self.robot', "'robot:='+robot['name']"):
            self.assertIn(shared, layout)
        mapping = (ROOT / 'simulation/verify_mapping.py').read_text()
        self.assertIn('motion_interlocks(robot_profile())', mapping)
        self.assertIn("'robot:='+robot_profile()['name']", mapping)
        self.assertNotIn('(.35 if turning else .55)', mapping)

    def test_layout_check_still_parses_on_python_before_3_12(self):
        import ast
        source = (ROOT / 'simulation/check_care_home.py').read_text()
        ast.parse(source, feature_version=(3, 9))

    def test_turtlebot_calibrated_diagnostics_stay_on_the_turtlebot(self):
        for name in ('verify_corner_tracking.py', 'verify_start_transition.py',
                     'verify_transition_tracking.py', 'verify_evidence_retry.py'):
            self.assertIn("'robot:=turtlebot3_burger'", (ROOT / 'simulation' / name).read_text(), name)

    def test_one_exploration_clearance_reaches_authority_controller_and_mission(self):
        navigation = (ROOT / 'ros2_ws/src/carehome_navigation/launch/navigation.launch.py').read_text()
        self.assertIn("'clearance_m': clearance", navigation)
        self.assertIn("'Transition.clearance_m': clearance", navigation)
        mission = (ROOT / 'ros2_ws/src/carehome_navigation/launch/mission.launch.py').read_text()
        self.assertIn("'clearance_m': clearance", mission)
        self.assertIn("'clearance_m': arg('clearance_m')", mission)
        controller = (ROOT / 'ros2_ws/src/carehome_navigation/src/transition_controller.cpp').read_text()
        self.assertIn('{"clearance_m",.22}', controller)
        self.assertIn('request->clearance=clearance_;', controller)
        self.assertNotIn('request->clearance=.22', controller)
        # The parameter default matches the TurtleBot's value in the robot list.
        self.assertEqual(robots.robot_profile(BURGER)['exploration_clearance_m'], 0.22)

    def test_mission_and_its_label_tool_share_one_default_robot(self):
        self.assertEqual(robots.mission_default_robot(), BURGER)
        mission = (ROOT / 'ros2_ws/src/carehome_navigation/launch/mission.launch.py').read_text()
        self.assertIn("DeclareLaunchArgument('robot', default_value=mission_default_robot()", mission)
        label = (ROOT / 'ros2_ws/src/carehome_navigation/carehome_navigation/label_destination.py').read_text()
        self.assertIn("'--robot', default=mission_default_robot()", label)

    def test_mission_reads_goal_tolerance_from_the_robots_own_nav2_settings(self):
        mission = (ROOT / 'ros2_ws/src/carehome_navigation/launch/mission.launch.py').read_text()
        self.assertIn("nav2_params_text(share/'config', robot['name'])", mission)
        self.assertNotIn("share/'config/nav2_params.yaml'", mission)

    def test_navigation_launch_helper_works_without_robot_or_clearance_settings(self):
        navigation = (ROOT / 'ros2_ws/src/carehome_navigation/launch/navigation.launch.py').read_text()
        self.assertIn("LaunchConfiguration('robot', default=default_robot())", navigation)
        self.assertIn("LaunchConfiguration('clearance_m', default='')", navigation)

    def test_trolley_checks_read_the_robot_from_the_running_simulation(self):
        check = (ROOT / 'ros2_ws/src/carehome_navigation/carehome_navigation/blocked_door_check.py').read_text()
        self.assertIn("'robot_description'", check)
        self.assertIn("'--robot', default=None", check)
        delivery = (ROOT / 'ros2_ws/src/carehome_navigation/carehome_navigation/delivery_blockage_check.py').read_text()
        self.assertIn("'--robot', default=None", delivery)
        self.assertEqual(delivery.count('node.confirm_robot()'), 1)
        self.assertEqual(check.count('node.confirm_robot()'), 1)


class WorldRenderingTests(unittest.TestCase):
    def test_every_world_can_hold_either_robot(self):
        self.assertGreaterEqual(len(WORLDS), 3)
        for world in WORLDS:
            for name in (CUSTOM, BURGER):
                robot = robots.robot_profile(name)
                root = ET.fromstring(robots.world_text_for(world.read_text(), robot))
                includes = [i for i in root.iter('include') if i.findtext('name') == 'carehome_robot']
                self.assertEqual(len(includes), 1, world.name)
                include = includes[0]
                self.assertEqual(include.findtext('uri'), 'model://' + robot['gazebo_model'])
                self.assertAlmostEqual(numbers(include.findtext('pose'))[2], robot['spawn_z_m'])
                # Ground truth for evaluation still comes from the world, not the model.
                self.assertIn('PosePublisher', include.find('plugin').get('name'))

    def test_only_the_robot_include_changes(self):
        for world in WORLDS:
            original = world.read_text()
            self.assertEqual(robots.world_text_for(original, robots.robot_profile(BURGER)), original)
            rendered = robots.world_text_for(original, robots.robot_profile(CUSTOM))
            before, after = ET.fromstring(original), ET.fromstring(rendered)
            keep = lambda root: [ET.tostring(e) for e in root.find('world')
                                 if not (e.tag == 'include' and e.findtext('name') == 'carehome_robot')]
            self.assertEqual(keep(before), keep(after), world.name)
            spawn_before = numbers(next(i for i in before.iter('include')
                                        if i.findtext('name') == 'carehome_robot').findtext('pose'))
            spawn_after = numbers(next(i for i in after.iter('include')
                                       if i.findtext('name') == 'carehome_robot').findtext('pose'))
            self.assertEqual(spawn_before[:2] + spawn_before[3:], spawn_after[:2] + spawn_after[3:])

    def test_render_writes_one_file_per_world_and_robot(self):
        with tempfile.TemporaryDirectory() as folder:
            a = robots.render_world(WORLDS[0], robots.robot_profile(CUSTOM), folder)
            b = robots.render_world(WORLDS[0], robots.robot_profile(BURGER), folder)
            self.assertNotEqual(a, b)
            self.assertIn('model://carehome_delivery_robot', a.read_text())
            self.assertIn('model://turtlebot3_burger', b.read_text())

    def test_each_launch_gets_its_own_copy(self):
        import shutil
        robot = robots.robot_profile(CUSTOM)
        first = robots.render_world(WORLDS[0], robot)
        second = robots.render_world(WORLDS[0], robot)
        try:
            self.assertNotEqual(first, second)       # side-by-side runs cannot overwrite each other
            self.assertEqual(first.read_text(), second.read_text())
        finally:
            shutil.rmtree(first.parent)
            shutil.rmtree(second.parent)

    def test_world_without_a_robot_is_rejected(self):
        with self.assertRaises(ValueError):
            robots.world_text_for('<sdf><world name="w"/></sdf>', robots.robot_profile(CUSTOM))


class ModelTests(unittest.TestCase):
    """The Gazebo model and the URDF describe the same robot as robots.json."""

    @classmethod
    def setUpClass(cls):
        cls.robot = robots.robot_profile(CUSTOM)
        cls.sdf = ET.parse(SIM / 'models/carehome_delivery_robot/model.sdf').getroot().find('model')
        cls.urdf = ET.parse(SIM / cls.robot['urdf']).getroot()

    def sdf_link(self, name):
        return next(link for link in self.sdf.findall('link') if link.get('name') == name)

    def test_same_frames_and_joints_as_the_robot_it_replaces(self):
        for name in ('base_footprint', 'base_link', 'base_scan', 'imu_link',
                     'wheel_left_link', 'wheel_right_link'):
            self.sdf_link(name)
            self.assertTrue(any(link.get('name') == name for link in self.urdf.findall('link')), name)
        for source in (self.sdf, self.urdf):
            joints = {joint.get('name') for joint in source.findall('joint')}
            self.assertLessEqual({'base_joint', 'wheel_left_joint', 'wheel_right_joint',
                                  'lidar_joint', 'imu_joint'}, joints)
        self.assertEqual(self.urdf.find('link').get('name'), 'base_footprint')

    def test_body_matches_the_footprint_and_height(self):
        box = self.sdf_link('base_link').find('collision[@name="body_collision"]')
        length, width, height = numbers(box.findtext('geometry/box/size'))
        centre = numbers(box.findtext('pose'))
        self.assertAlmostEqual(length, 0.60)
        self.assertAlmostEqual(width, 0.50)
        self.assertAlmostEqual(centre[2] + height / 2, self.robot['height_m'])
        self.assertEqual((centre[0], centre[1]), (0.0, 0.0))     # turns about its centre
        urdf_box = numbers(self.urdf.find('link[@name="base_link"]/collision/geometry/box').get('size'))
        self.assertEqual(urdf_box, [length, width, height])

    def test_drive_plugin_matches_the_wheels(self):
        plugin = next(p for p in self.sdf.findall('plugin') if 'DiffDrive' in p.get('name'))
        separation = float(plugin.findtext('wheel_separation'))
        radius = float(plugin.findtext('wheel_radius'))
        self.assertAlmostEqual(separation, self.robot['wheel_separation_m'])
        self.assertAlmostEqual(radius, self.robot['wheel_radius_m'])
        left = numbers(self.sdf_link('wheel_left_link').findtext('pose'))
        right = numbers(self.sdf_link('wheel_right_link').findtext('pose'))
        self.assertAlmostEqual(left[1] - right[1], separation)
        self.assertEqual((left[0], right[0]), (0.0, 0.0))        # axle through the centre
        self.assertAlmostEqual(left[2], radius)
        for side, y in (('left', separation / 2), ('right', -separation / 2)):
            origin = numbers(self.urdf.find('joint[@name="wheel_%s_joint"]/origin' % side).get('xyz'))
            self.assertEqual(origin, [0.0, y, radius])
            wheel = self.sdf_link('wheel_%s_link' % side)
            self.assertAlmostEqual(float(wheel.findtext('collision/geometry/cylinder/radius')), radius)
        self.assertLess(separation, 0.50)                        # wheels inside the body width

    def test_drive_plugin_uses_the_bridged_topics_and_frames(self):
        plugin = next(p for p in self.sdf.findall('plugin') if 'DiffDrive' in p.get('name'))
        self.assertEqual(plugin.findtext('topic'), 'cmd_vel')
        self.assertEqual(plugin.findtext('odom_topic'), 'odom')
        self.assertEqual(plugin.findtext('tf_topic'), '/tf')
        self.assertEqual(plugin.findtext('frame_id'), 'odom')
        self.assertEqual(plugin.findtext('child_frame_id'), 'base_footprint')
        states = next(p for p in self.sdf.findall('plugin') if 'JointStatePublisher' in p.get('name'))
        self.assertEqual(states.findtext('topic'), 'joint_states')
        # The world attaches the ground-truth pose publisher; a second one would double it.
        self.assertFalse(any('PosePublisher' in p.get('name') for p in self.sdf.iter('plugin')))

    def test_lidar_is_a_full_circle_on_the_turning_centre(self):
        link = self.sdf_link('base_scan')
        pose = numbers(link.findtext('pose'))
        self.assertEqual(pose[:3], self.robot['lidar_offset_m'])
        urdf = numbers(self.urdf.find('joint[@name="lidar_joint"]/origin').get('xyz'))
        self.assertEqual(urdf, self.robot['lidar_offset_m'])
        sensor = link.find('sensor')
        self.assertEqual(sensor.get('type'), 'gpu_lidar')
        self.assertEqual(sensor.findtext('topic'), 'scan')
        self.assertEqual(sensor.findtext('gz_frame_id'), 'base_scan')
        scan = sensor.find('lidar/scan/horizontal')
        self.assertEqual(int(scan.findtext('samples')), 360)
        self.assertEqual(float(scan.findtext('min_angle')), 0.0)   # ray 0 points forward
        self.assertGreater(float(scan.findtext('max_angle')), 6.2)
        self.assertGreaterEqual(float(sensor.findtext('update_rate')), 5.0)

    def test_lidar_sees_the_trolley_and_stays_below_the_walls(self):
        z = self.robot['lidar_offset_m'][2]
        self.assertTrue(0.05 < z < 0.70)       # doorway trolley body spans 0.05-0.70 m
        self.assertLess(z, 0.5)                # beds are 0.5 m tall, walls 1.0 m

    def test_robot_stays_visible_and_clickable_in_the_gazebo_window(self):
        for visual in self.sdf.iter('visual'):
            flags = int(visual.findtext('visibility_flags'))
            self.assertTrue(flags & 0x0FFFFFFF)      # drawn by ordinary cameras
            self.assertTrue(flags & 0x2)             # gz-rendering's "selectable" bit

    def test_lidar_does_not_see_the_robot_itself(self):
        mask = int(self.sdf_link('base_scan').findtext('sensor/lidar/visibility_mask'))
        visuals = list(self.sdf.iter('visual'))
        self.assertGreater(len(visuals), 10)
        for visual in visuals:
            flags = int(visual.findtext('visibility_flags'))
            self.assertEqual(flags & mask, 0, visual.get('name'))
        self.assertNotEqual(mask, 0)

    def test_centre_of_mass_is_low_so_the_tall_body_does_not_tip(self):
        inertial = self.sdf_link('base_link').find('inertial')
        height = numbers(inertial.findtext('pose'))[2]
        self.assertLess(height, 0.3)
        # Braking hard enough to tip needs more than g * (caster reach / mass height).
        self.assertGreater(9.81 * 0.23 / height, 5.0)

    def test_one_compartment_per_room_and_a_locked_medication_compartment(self):
        names = {visual.get('name') for visual in self.sdf_link('base_link').findall('visual')}
        for name in ('compartment_room_1', 'compartment_room_2', 'compartment_room_3',
                     'compartment_medication_locked'):
            self.assertIn(name + '_visual', names)
            self.assertIsNotNone(self.urdf.find('link[@name="base_link"]/visual[@name="%s"]' % name))


class TrolleyGapTests(unittest.TestCase):
    FOOTPRINT = [[0.30, 0.25], [0.30, -0.25], [-0.30, -0.25], [-0.30, 0.25]]

    def test_gap_is_measured_from_the_front_when_facing_the_trolley(self):
        self.assertAlmostEqual(footprint_clearance_to_box(BOX, 0.5, 0.0, 0.0, self.FOOTPRINT), 0.2)

    def test_gap_is_measured_from_the_side_when_driving_past(self):
        gap = footprint_clearance_to_box(BOX, 0.5, 0.0, math.pi / 2, self.FOOTPRINT)
        self.assertAlmostEqual(gap, 0.25)

    def test_a_corner_can_be_the_closest_point(self):
        gap = footprint_clearance_to_box(BOX, 0.4, 0.0, math.pi / 4, self.FOOTPRINT)
        reach = (0.30 + 0.25) / math.sqrt(2)
        self.assertAlmostEqual(gap, 1.0 - 0.4 - reach)

    def test_overlap_is_negative(self):
        self.assertLess(footprint_clearance_to_box(BOX, 0.75, 0.0, 0.0, self.FOOTPRINT), 0.0)
        self.assertLess(footprint_clearance_to_box(BOX, 1.3, 0.0, 0.3, self.FOOTPRINT), 0.0)
        # A circle of the old 0.11 m radius would have called this pose clear.
        self.assertGreater(clearance_to_box(BOX, 0.75, 0.0, 0.11), 0.0)

    def test_gap_beyond_a_corner_of_the_trolley(self):
        gap = footprint_clearance_to_box(BOX, 0.4, 1.2, 0.0, self.FOOTPRINT)
        self.assertAlmostEqual(gap, math.hypot(1.0 - 0.7, 0.95 - 0.65))

    def test_each_robot_is_measured_with_its_own_shape(self):
        custom = body_clearance_to_box(BOX, 0.5, 0.0, 0.0, robots.robot_profile(CUSTOM))
        burger = body_clearance_to_box(BOX, 0.5, 0.0, 0.0, robots.robot_profile(BURGER))
        self.assertAlmostEqual(custom, 0.2)
        self.assertAlmostEqual(burger, 0.5 - 0.11)


@unittest.skipIf(yaml is None, 'PyYAML is not installed')
class RobotNav2ParamsTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.base = yaml.safe_load((NAV / 'config/nav2_params.yaml').read_text())
        cls.custom = yaml.safe_load(nav2_params_text(NAV / 'config', CUSTOM))
        cls.robot = robots.robot_profile(CUSTOM)

    def costmaps(self, params):
        return (params['local_costmap']['local_costmap']['ros__parameters'],
                params['global_costmap']['global_costmap']['ros__parameters'])

    def test_merge_keeps_everything_that_is_not_overridden(self):
        self.assertEqual(merged({'a': {'b': 1, 'c': 2}, 'd': 3}, {'a': {'c': 5}}),
                         {'a': {'b': 1, 'c': 5}, 'd': 3})
        self.assertEqual(set(self.custom), set(self.base))
        for node in self.base:
            if node not in ('local_costmap', 'global_costmap'):
                self.assertEqual(set(self.custom[node]['ros__parameters']),
                                 set(self.base[node]['ros__parameters']), node)
        self.assertEqual(self.custom['planner_server'], self.base['planner_server'])
        self.assertEqual(self.custom['collision_monitor'], self.base['collision_monitor'])

    def test_an_emptied_override_section_inherits_instead_of_erasing(self):
        self.assertEqual(merged({'a': {'b': 1}, 'd': 3}, {'a': None}), {'a': {'b': 1}, 'd': 3})
        self.assertEqual(merged({'a': {'b': {'c': 1, 'e': 2}}}, {'a': {'b': None}}),
                         {'a': {'b': {'c': 1, 'e': 2}}})

    def test_turtlebot_uses_the_shared_file_unchanged(self):
        with tempfile.TemporaryDirectory() as folder:
            self.assertEqual(nav2_params_for(NAV / 'config', BURGER, folder),
                             NAV / 'config/nav2_params.yaml')
            path = nav2_params_for(NAV / 'config', CUSTOM, folder)
            self.assertEqual(path.parent, Path(folder))
            self.assertEqual(yaml.safe_load(path.read_text()), self.custom)

    def test_every_override_file_belongs_to_a_listed_robot(self):
        for path in (NAV / 'config/robots').glob('*.yaml'):
            self.assertIn(path.stem, robots.robot_names())

    def test_both_costmaps_use_the_real_footprint(self):
        for costmap in self.costmaps(self.custom):
            self.assertEqual(yaml.safe_load(costmap['footprint']), self.robot['footprint_m'])

    def test_inflation_reaches_past_the_turning_circle_but_leaves_doors_open(self):
        turning = robots.circumscribed_radius(self.robot)
        inscribed = robots.inscribed_radius(self.robot)
        for costmap in self.costmaps(self.custom):
            layer = costmap['inflation_layer']
            self.assertGreater(layer['inflation_radius'], turning + 0.2)
            self.assertLessEqual(layer['cost_scaling_factor'], 3.0)
            # Cells nearer than the inscribed radius to a door jamb are impassable for the
            # planner; the strip left in the middle of a room door must stay wide.
            self.assertGreaterEqual(DOOR_WIDTH - 2 * inscribed, 0.6)
            # Cost at the middle of the door stays far below "certain collision" (253).
            middle = 252 * math.exp(-layer['cost_scaling_factor'] * (DOOR_WIDTH / 2 - inscribed))
            self.assertLess(middle, 128)

    def test_speeds_stay_within_what_the_drive_allows_and_accelerations_are_gentle(self):
        sdf = ET.parse(SIM / 'models/carehome_delivery_robot/model.sdf').getroot().find('model')
        plugin = next(p for p in sdf.findall('plugin') if 'DiffDrive' in p.get('name'))
        smoother = self.custom['velocity_smoother']['ros__parameters']
        self.assertLessEqual(smoother['max_velocity'][0], float(plugin.findtext('max_linear_velocity')))
        self.assertLessEqual(smoother['max_velocity'][2], float(plugin.findtext('max_angular_velocity')))
        self.assertLessEqual(smoother['max_accel'][0], float(plugin.findtext('max_linear_acceleration')))
        self.assertLessEqual(smoother['max_accel'][0], 1.0)
        self.assertLessEqual(smoother['max_accel'][2], 1.5)
        follow = self.custom['controller_server']['ros__parameters']['FollowPath']
        self.assertLessEqual(follow['desired_linear_vel'], smoother['max_velocity'][0])
        self.assertLessEqual(follow['rotate_to_heading_angular_vel'], smoother['max_velocity'][2])

    def test_safety_layer_follows_the_costmap_footprint(self):
        monitor = self.custom['collision_monitor']['ros__parameters']
        self.assertEqual(monitor['polygons'], ['FootprintApproach'])
        self.assertEqual(monitor['FootprintApproach']['footprint_topic'],
                         '/local_costmap/published_footprint')

    def test_transition_lookahead_still_exceeds_the_goal_tolerance(self):
        controller = self.custom['controller_server']['ros__parameters']
        self.assertGreater(controller['Transition']['lookahead_dist'],
                           controller['general_goal_checker']['xy_goal_tolerance'])


class LaunchWiringTests(unittest.TestCase):
    def read(self, path):
        return (ROOT / 'ros2_ws/src' / path).read_text()

    def test_every_launch_file_passes_the_robot_choice_down(self):
        for path in ('carehome_simulation/launch/mapping.launch.py',
                     'carehome_navigation/launch/navigation.launch.py',
                     'carehome_navigation/launch/delivery_navigation.launch.py',
                     'carehome_navigation/launch/mission.launch.py'):
            text = self.read(path)
            self.assertIn("DeclareLaunchArgument('robot'", text, path)
            self.assertRegex(text, r"'robot':\s*(LaunchConfiguration|arg)\('robot'\)", path)
        simulation = self.read('carehome_simulation/launch/simulation.launch.py')
        self.assertIn('DeclareLaunchArgument("robot"', simulation)
        self.assertIn('render_world(', simulation)
        self.assertNotIn('turtlebot3', simulation)

    def test_navigation_loads_the_selected_robots_nav2_settings(self):
        text = self.read('carehome_navigation/launch/navigation.launch.py')
        self.assertIn("nav2_params_for(share / 'config', robot)", text)

    def test_urdf_and_robot_list_are_installed(self):
        cmake = self.read('carehome_simulation/CMakeLists.txt')
        self.assertRegex(cmake, r'install\(DIRECTORY[^)]*\bmodels\b[^)]*\bconfig\b[^)]*\burdf\b')

    def test_test_scripts_switch_robot_with_one_variable(self):
        script = (ROOT / 'simulation/verify_navigation.sh').read_text()
        self.assertIn('export CAREHOME_ROBOT="$ROBOT"', script)


if __name__ == '__main__':
    unittest.main()
