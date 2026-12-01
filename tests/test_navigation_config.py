"""Nav2 configuration and room-goal checks that run without ROS installed."""
import json
import math
from pathlib import Path
import sys
import unittest

ROOT = Path(__file__).resolve().parents[1]
PACKAGE = ROOT / 'ros2_ws/src/carehome_navigation'
sys.path.insert(0, str(PACKAGE))
from carehome_navigation.room_goal import (clearance_to_box, goal_for, inside_room, load_fixture,
                                           obstacle_box, yaw_to_quaternion)

try:
    import yaml
except ImportError:  # host Python without PyYAML; the container has it
    yaml = None

# Documented spawn pose (simulation/README.md); SLAM's map origin is this pose.
SPAWN = (-3.1, -4.0)


class RoomGoalTests(unittest.TestCase):
    def setUp(self):
        self.fixture = load_fixture(PACKAGE / 'config/room_goals.json')

    def test_fixture_is_marked_as_test_only_in_map_frame(self):
        self.assertTrue(self.fixture['test_fixture'])
        self.assertEqual(self.fixture['frame_id'], 'map')

    def test_each_goal_lands_inside_its_own_room_and_clear_of_the_bed(self):
        for room in ('room_1', 'room_2', 'room_3'):
            x, y, _ = goal_for(self.fixture, room)
            world = (x + SPAWN[0], y + SPAWN[1])
            self.assertTrue(inside_room(self.fixture, room, *world), room)
            # Beds start at world x = 3.7; keep the robot (radius 0.11) well in front.
            self.assertLess(world[0] + 0.11, 3.7 - 0.5, room)
            others = {'room_1', 'room_2', 'room_3'} - {room}
            self.assertFalse(any(inside_room(self.fixture, o, *world) for o in others))

    def test_corridor_and_unknown_rooms_are_rejected(self):
        self.assertFalse(inside_room(self.fixture, 'room_2', 0.0, 0.0))
        self.assertIsNone(inside_room(self.fixture, 'kitchen', 0.0, 0.0))
        with self.assertRaises(ValueError):
            goal_for(self.fixture, 'kitchen')

    def test_bad_goal_values_are_rejected(self):
        for bad in (math.nan, True, '1', None):
            with self.assertRaises(ValueError):
                goal_for({'rooms': {'r': {'x': bad, 'y': 0, 'yaw': 0}}}, 'r')

    def test_trolley_footprint_covers_room_2_doorway(self):
        # Room 2's doorway gap is y in [-0.6, 0.6] in the resident corridor wall
        # at x = 1.275; the trolley must span it so no route into Room 2 exists.
        box = obstacle_box(self.fixture, 'doorway_trolley')
        self.assertLessEqual(box['y_min'], -0.6)
        self.assertGreaterEqual(box['y_max'], 0.6)
        self.assertLess(box['x_min'], 1.275)
        self.assertGreater(box['x_max'], 1.275)
        with self.assertRaises(ValueError):
            obstacle_box(self.fixture, 'sofa')

    def test_clearance_to_box_for_a_round_robot(self):
        box = {'x_min': 1.0, 'x_max': 1.55, 'y_min': -0.65, 'y_max': 0.65}
        self.assertAlmostEqual(clearance_to_box(box, 0.5, 0.0, 0.11), 0.39)   # west of it
        self.assertAlmostEqual(clearance_to_box(box, 1.2, -1.0, 0.11), 0.24)  # south of it
        self.assertAlmostEqual(clearance_to_box(box, 0.7, 0.95, 0.0), 0.3 * 2 ** 0.5)  # corner
        self.assertAlmostEqual(clearance_to_box(box, 0.95, 0.0, 0.11), -0.06)  # touching
        self.assertLess(clearance_to_box(box, 1.2, 0.0, 0.11), -0.11)          # centre inside

    def test_task_manager_destinations_match_the_room_goals(self):
        # The task manager drives to carehome_destinations.json and the detector
        # measures straight-line progress to the same poses; keep them identical.
        destinations = json.loads((PACKAGE / 'config/carehome_destinations.json').read_text())
        self.assertTrue(destinations['test_fixture'])
        self.assertEqual(destinations['frame_id'], 'map')
        self.assertEqual(set(destinations['destinations']), set(self.fixture['rooms']))
        for room, pose in destinations['destinations'].items():
            self.assertEqual(tuple(pose[k] for k in ('x', 'y', 'yaw')), goal_for(self.fixture, room))
            self.assertNotIn('path_cost', pose)  # real path costs are not known yet

    def test_quaternion_is_normalised(self):
        q = yaw_to_quaternion(math.pi / 2)
        self.assertAlmostEqual(sum(v * v for v in q), 1.0)
        self.assertAlmostEqual(q[2], math.sqrt(0.5))


@unittest.skipIf(yaml is None, 'PyYAML not installed')
class Nav2ParamsTests(unittest.TestCase):
    def setUp(self):
        self.params = yaml.safe_load((PACKAGE / 'config/nav2_params.yaml').read_text())

    def nodes(self):
        for name, block in self.params.items():
            if 'ros__parameters' in block:
                yield name, block['ros__parameters']
            else:  # costmaps nest one level deeper
                for inner, inner_block in block.items():
                    yield inner, inner_block['ros__parameters']

    def test_slam_is_the_only_localisation(self):
        self.assertNotIn('amcl', self.params)
        self.assertNotIn('map_server', self.params)
        static = self.params['global_costmap']['global_costmap']['ros__parameters']['static_layer']
        self.assertEqual(static['map_topic'], '/map')

    def test_live_global_clearing_preserves_unobserved_cells_and_far_wall_endpoints(self):
        costmap = self.params['global_costmap']['global_costmap']['ros__parameters']
        self.assertTrue(costmap['track_unknown_space'])
        layer = costmap['obstacle_layer']
        self.assertEqual(layer['plugin'], 'carehome_navigation::LiveObstacleLayer')
        self.assertEqual(layer['combination_method'], 0)
        self.assertFalse(layer['footprint_clearing_enabled'])
        scan = layer['scan']
        self.assertTrue(scan['clearing'] and scan['marking'] and scan['inf_is_valid'])
        self.assertLess(scan['raytrace_max_range'], scan['obstacle_max_range'])

    def test_every_node_uses_sim_time_and_matching_frames(self):
        for name, params in self.nodes():
            self.assertIs(params.get('use_sim_time'), True, name)
            for key in ('robot_base_frame', 'base_frame_id'):
                if key in params:
                    self.assertEqual(params[key], 'base_footprint', name)

    def test_global_costmap_reaches_every_room_from_the_start(self):
        # Regression: a costmap sized to the partial SLAM map rejected Room 2
        # with GOAL_OUTSIDE_MAP (204). The rolling window must contain each goal.
        costmap = self.params['global_costmap']['global_costmap']['ros__parameters']
        self.assertTrue(costmap['rolling_window'])
        fixture = load_fixture(PACKAGE / 'config/room_goals.json')
        for room in fixture['rooms']:
            x, y, _ = goal_for(fixture, room)  # map origin is the start pose
            self.assertLess(abs(x) + 0.5, costmap['width'] / 2, room)
            self.assertLess(abs(y) + 0.5, costmap['height'] / 2, room)

    def test_planner_may_plan_through_unknown_space(self):
        # The SLAM map is partial at delivery start; without this, goals in
        # rooms the robot has not seen yet are unreachable.
        planner = self.params['planner_server']['ros__parameters']['GridBased']
        self.assertEqual(planner['plugin'], 'nav2_navfn_planner::NavfnPlanner')
        self.assertIs(planner['allow_unknown'], True)

    def test_wall_padding_keeps_plans_off_doorway_corners(self):
        # Regression: 0.4 m / 4.0 inflation let plans clip the nurse-station
        # doorway corner. Both costmaps must use the wider, gentler padding,
        # and a 1.2 m resident doorway must still leave the centre passable.
        for name in ('local_costmap', 'global_costmap'):
            inflation = self.params[name][name]['ros__parameters']['inflation_layer']
            self.assertGreaterEqual(inflation['inflation_radius'], 0.55, name)
            self.assertLessEqual(inflation['cost_scaling_factor'], 3.0, name)
        planner = self.params['planner_server']['ros__parameters']['GridBased']
        self.assertIs(planner['use_astar'], False)

    def test_collision_monitor_is_last_before_cmd_vel(self):
        monitor = self.params['collision_monitor']['ros__parameters']
        self.assertEqual(monitor['cmd_vel_out_topic'], 'cmd_vel')
        self.assertEqual(monitor['cmd_vel_in_topic'], 'cmd_vel_smoothed')
        self.assertEqual(monitor['FootprintApproach']['action_type'], 'approach')
        self.assertIn('FootprintApproach', monitor['polygons'])

    def test_no_safety_zone_can_freeze_the_robot_in_place(self):
        # Regression: a 0.17 m "stop" circle around the robot zeroed every
        # command near a wall corner, including spin/back-up recoveries, and
        # the robot never moved again. Only motion-aware zones are allowed.
        monitor = self.params['collision_monitor']['ros__parameters']
        for name in monitor['polygons']:
            if monitor[name].get('enabled', True):
                self.assertNotIn(monitor[name]['action_type'], ('stop', 'slowdown', 'limit'), name)

    def test_speed_limits_respect_turtlebot3_burger(self):
        smoother = self.params['velocity_smoother']['ros__parameters']
        self.assertLessEqual(smoother['max_velocity'][0], 0.22)
        self.assertLessEqual(abs(smoother['max_velocity'][2]), 2.84)

    def test_nav2_is_started_by_the_bringup_helper_not_autostart(self):
        # Regression: autostart aborted the whole bringup when bt_navigator
        # answered get_state late, leaving Nav2 inactive for the run.
        manager = self.params['lifecycle_manager_navigation']['ros__parameters']
        self.assertIs(manager['autostart'], False)
        launch = (PACKAGE / 'launch/navigation.launch.py').read_text()
        self.assertIn("executable='nav2_bringup'", launch)
        self.assertIn('scripts/nav2_bringup', (PACKAGE / 'CMakeLists.txt').read_text())

    def test_lifecycle_manager_starts_every_configured_server(self):
        managed = set(self.params['lifecycle_manager_navigation']['ros__parameters']['node_names'])
        launch = (PACKAGE / 'launch/navigation.launch.py').read_text()
        for node in managed:
            self.assertIn("'%s'" % node, launch)


class ContainerRegistrationTests(unittest.TestCase):
    def test_container_installs_and_builds_navigation_package(self):
        dockerfile = (ROOT / '.devcontainer/Dockerfile').read_text()
        ignore = (ROOT / '.devcontainer/Dockerfile.dockerignore').read_text()
        setup = (ROOT / '.devcontainer/setup.sh').read_text()
        self.assertIn('carehome_navigation/package.xml', dockerfile)
        self.assertIn('!ros2_ws/src/carehome_navigation/package.xml', ignore)
        self.assertIn('carehome_navigation', setup)


if __name__ == '__main__':
    unittest.main()
