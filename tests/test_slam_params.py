"""Per-robot SLAM settings: the lidar range SLAM uses is the range the robot's sensor has."""
import importlib.util
import json
from pathlib import Path
import sys
import tempfile
import types
import unittest
from unittest import mock
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
SIM = ROOT / 'ros2_ws/src/carehome_simulation'
NAV = ROOT / 'ros2_ws/src/carehome_navigation'
sys.path.insert(0, str(SIM))
from carehome_simulation import robots

try:
    import yaml
    from carehome_simulation.slam_params import (merged, overrides_file, slam_parameters,
                                                 slam_params_for, slam_params_text)
except ImportError:  # host Python without PyYAML; the container has it
    yaml = None

CUSTOM = 'carehome_delivery_robot'
BURGER = 'turtlebot3_burger'
CONFIG = SIM / 'config'


def custom_lidar():
    model = ET.parse(SIM / 'models/carehome_delivery_robot/model.sdf').getroot().find('model')
    link = next(link for link in model.findall('link') if link.get('name') == 'base_scan')
    return link.find('sensor')


class LidarRangeInRobotListTests(unittest.TestCase):
    def test_custom_robot_reaches_8_m_and_the_turtlebot_3_5_m(self):
        self.assertEqual(robots.robot_profile(CUSTOM)['lidar_max_range_m'], 8.0)
        self.assertEqual(robots.robot_profile(BURGER)['lidar_max_range_m'], 3.5)

    def test_model_range_matches_the_robot_list(self):
        lidar = custom_lidar().find('lidar')
        self.assertEqual(float(lidar.findtext('range/max')),
                         robots.robot_profile(CUSTOM)['lidar_max_range_m'])

    def test_only_the_maximum_range_differs_from_the_turtlebot_lds(self):
        sensor = custom_lidar()
        lidar = sensor.find('lidar')
        self.assertEqual(float(lidar.findtext('range/min')), 0.12)
        self.assertEqual(float(lidar.findtext('range/resolution')), 0.015)
        self.assertEqual(int(lidar.findtext('scan/horizontal/samples')), 360)
        self.assertEqual(lidar.findtext('noise/type'), 'gaussian')
        self.assertEqual(float(lidar.findtext('noise/mean')), 0.0)
        self.assertEqual(float(lidar.findtext('noise/stddev')), 0.01)
        self.assertEqual(float(sensor.findtext('update_rate')), 5.0)

    def test_model_comments_no_longer_claim_the_turtlebot_range(self):
        text = (SIM / 'models/carehome_delivery_robot/model.sdf').read_text()
        self.assertNotIn('Same scan characteristics as the TurtleBot3 LDS', text)
        self.assertNotIn('LiDAR characteristics as the TurtleBot3 Burger', text)

    def test_urdf_states_no_lidar_range_that_could_disagree(self):
        urdf = (SIM / robots.robot_profile(CUSTOM)['urdf']).read_text()
        for word in ('<range', '<ray', '<lidar', 'max_range'):
            self.assertNotIn(word, urdf)

    def test_a_listed_range_must_be_a_positive_number(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / 'robots.json'
            for bad in (0, -1.0, '8.0', True, float('inf')):
                path.write_text(json.dumps({
                    'default_robot': 'a', 'mission_default_robot': 'a',
                    'robots': {'a': {'radius_m': 0.1, 'lidar_max_range_m': bad}}}))
                with self.assertRaisesRegex(ValueError, 'lidar_max_range_m'):
                    robots.load_robots(path)
            path.write_text(json.dumps({'default_robot': 'a', 'mission_default_robot': 'a',
                                        'robots': {'a': {'radius_m': 0.1, 'lidar_max_range_m': 6}}}))
            self.assertEqual(robots.robot_profile('a', path)['lidar_max_range_m'], 6)
            # Older robot lists without the field still load.
            path.write_text(json.dumps({'default_robot': 'a', 'mission_default_robot': 'a',
                                        'robots': {'a': {'radius_m': 0.1}}}))
            self.assertNotIn('lidar_max_range_m', robots.robot_profile('a', path))

    def test_installed_turtlebot_model_has_the_listed_range(self):
        try:
            from ament_index_python.packages import get_package_share_directory
            share = Path(get_package_share_directory('turtlebot3_gazebo'))
        except Exception:
            self.skipTest('turtlebot3_gazebo is not installed')
        path = share / 'models/turtlebot3_burger/model.sdf'
        if not path.is_file():
            self.skipTest('turtlebot3_burger model not found')
        model = ET.parse(path).getroot()
        ranges = [float(node.findtext('max')) for node in model.iter('range')]
        self.assertEqual(ranges, [robots.robot_profile(BURGER)['lidar_max_range_m']])


@unittest.skipIf(yaml is None, 'PyYAML is not installed')
class RobotSlamParamsTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.base = yaml.safe_load((CONFIG / 'slam.yaml').read_text())

    def test_shared_file_keeps_the_turtlebot_range(self):
        self.assertEqual(self.base['slam_toolbox']['ros__parameters']['max_laser_range'], 3.5)

    def test_slam_range_equals_the_sensor_range_for_every_robot(self):
        for name in robots.robot_names():
            with self.subTest(robot=name):
                self.assertEqual(slam_parameters(CONFIG, name)['max_laser_range'],
                                 robots.robot_profile(name)['lidar_max_range_m'])
        self.assertEqual(slam_parameters(CONFIG, CUSTOM)['max_laser_range'],
                         float(custom_lidar().findtext('lidar/range/max')))

    def test_override_changes_the_range_and_nothing_else(self):
        custom = yaml.safe_load(slam_params_text(CONFIG, CUSTOM))
        self.assertEqual(set(custom), set(self.base))
        ours, shared = (data['slam_toolbox']['ros__parameters'] for data in (custom, self.base))
        self.assertEqual(list(ours), list(shared))        # same keys, same order
        self.assertEqual({key for key in shared if ours[key] != shared[key]}, {'max_laser_range'})
        override = yaml.safe_load(overrides_file(CONFIG, CUSTOM).read_text())
        self.assertEqual(override, {'slam_toolbox': {'ros__parameters': {'max_laser_range': 8.0}}})

    def test_turtlebot_uses_the_shared_file_unchanged(self):
        self.assertFalse(overrides_file(CONFIG, BURGER).exists())
        self.assertEqual(yaml.safe_load(slam_params_text(CONFIG, BURGER)), self.base)
        with tempfile.TemporaryDirectory() as folder:
            self.assertEqual(slam_params_for(CONFIG, BURGER, folder), CONFIG / 'slam.yaml')
            self.assertEqual(list(Path(folder).iterdir()), [])

    def test_custom_robot_gets_a_merged_file(self):
        with tempfile.TemporaryDirectory() as folder:
            path = slam_params_for(CONFIG, CUSTOM, folder)
            self.assertEqual(path.parent, Path(folder))
            self.assertEqual(yaml.safe_load(path.read_text()),
                             yaml.safe_load(slam_params_text(CONFIG, CUSTOM)))
            self.assertEqual(
                yaml.safe_load(path.read_text())['slam_toolbox']['ros__parameters']['max_laser_range'], 8.0)
        self.assertEqual((CONFIG / 'slam.yaml').read_text().count('max_laser_range: 3.5'), 1)

    def test_each_launch_gets_its_own_copy(self):
        first = slam_params_for(CONFIG, CUSTOM)
        second = slam_params_for(CONFIG, CUSTOM)
        try:
            self.assertNotEqual(first, second)
            self.assertEqual(first.read_text(), second.read_text())
        finally:
            for path in (first, second):
                path.unlink()
                path.parent.rmdir()

    def test_merge_matches_the_nav2_helper_it_copies(self):
        self.assertEqual(merged({'a': {'b': 1, 'c': 2}, 'd': 3}, {'a': {'c': 5}}),
                         {'a': {'b': 1, 'c': 5}, 'd': 3})
        self.assertEqual(merged({'a': {'b': 1}, 'd': 3}, {'a': None}), {'a': {'b': 1}, 'd': 3})
        self.assertEqual(merged({'a': 1}, {'e': {'f': 2}}), {'a': 1, 'e': {'f': 2}})

    def test_an_empty_override_file_changes_nothing(self):
        with tempfile.TemporaryDirectory() as folder:
            config = Path(folder)
            (config / 'slam.yaml').write_text((CONFIG / 'slam.yaml').read_text())
            (config / 'slam_robots').mkdir()
            (config / 'slam_robots/x.yaml').write_text('# nothing yet\n')
            self.assertEqual(yaml.safe_load(slam_params_text(config, 'x')), self.base)

    def test_every_override_file_belongs_to_a_listed_robot(self):
        files = list((CONFIG / 'slam_robots').glob('*.yaml'))
        self.assertEqual([path.stem for path in files], [CUSTOM])

    def test_simulation_package_does_not_import_navigation(self):
        text = (SIM / 'carehome_simulation/slam_params.py').read_text()
        self.assertNotIn('carehome_navigation.', text.split('"""')[2])


class Recorded:
    """Stand-in for a launch action: remembers how it was built."""

    def __init__(self, *args, **kwargs):
        self.args, self.kwargs = args, kwargs


class Configuration(Recorded):
    def perform(self, context):
        return context[self.args[0]]


def fake_launch_modules(shares):
    def module(name, **members):
        made = types.ModuleType(name)
        for key, value in members.items():
            setattr(made, key, value)
        return made
    kinds = {name: type(name, (Recorded,), {}) for name in (
        'LaunchDescription', 'DeclareLaunchArgument', 'IncludeLaunchDescription', 'OpaqueFunction',
        'IfCondition', 'PythonLaunchDescriptionSource', 'Node')}
    return kinds, {
        'ament_index_python': module('ament_index_python'),
        'ament_index_python.packages': module('ament_index_python.packages',
                                              get_package_share_directory=lambda name: str(shares[name])),
        'launch': module('launch', LaunchDescription=kinds['LaunchDescription']),
        'launch.actions': module('launch.actions', **{name: kinds[name] for name in (
            'DeclareLaunchArgument', 'IncludeLaunchDescription', 'OpaqueFunction')}),
        'launch.conditions': module('launch.conditions', IfCondition=kinds['IfCondition']),
        'launch.launch_description_sources': module(
            'launch.launch_description_sources',
            PythonLaunchDescriptionSource=kinds['PythonLaunchDescriptionSource']),
        'launch.substitutions': module('launch.substitutions', LaunchConfiguration=Configuration),
        'launch_ros': module('launch_ros'),
        'launch_ros.actions': module('launch_ros.actions', Node=kinds['Node']),
    }


@unittest.skipIf(yaml is None, 'PyYAML is not installed')
class MappingLaunchTests(unittest.TestCase):
    """mapping.launch.py run against stand-in launch classes, so no ROS is needed."""

    def slam_include(self, robot):
        kinds, modules = fake_launch_modules({'carehome_simulation': SIM,
                                              'slam_toolbox': Path('/opt/slam_toolbox')})
        with mock.patch.dict(sys.modules, modules):
            spec = importlib.util.spec_from_file_location('mapping_launch_under_test',
                                                          SIM / 'launch/mapping.launch.py')
            launch_file = importlib.util.module_from_spec(spec)
            spec.loader.exec_module(launch_file)
            actions = launch_file.generate_launch_description().args[0]
            # SLAM is started only by the per-robot function, never with a fixed file.
            direct = [a for a in actions if isinstance(a, kinds['IncludeLaunchDescription'])]
            self.assertTrue(all('slam_params_file' not in dict(a.kwargs['launch_arguments'])
                                for a in direct))
            deferred = [a for a in actions if isinstance(a, kinds['OpaqueFunction'])]
            self.assertEqual(len(deferred), 1)
            included = deferred[0].kwargs['function']({'robot': robot})
        self.assertEqual(len(included), 1)
        self.assertEqual(included[0].args[0].args[0], '/opt/slam_toolbox/launch/online_async_launch.py')
        return dict(included[0].kwargs['launch_arguments'])

    def test_custom_robot_slam_is_started_with_the_merged_8_m_file(self):
        arguments = self.slam_include(CUSTOM)
        path = Path(arguments['slam_params_file'])
        try:
            self.assertNotEqual(path, CONFIG / 'slam.yaml')
            self.assertEqual(yaml.safe_load(path.read_text()),
                             yaml.safe_load(slam_params_text(CONFIG, CUSTOM)))
        finally:
            path.unlink()
            path.parent.rmdir()
        self.assertEqual({key: arguments[key] for key in ('use_sim_time', 'autostart',
                                                          'use_lifecycle_manager')},
                         {'use_sim_time': 'true', 'autostart': 'true', 'use_lifecycle_manager': 'false'})

    def test_turtlebot_slam_is_started_with_the_shared_file(self):
        self.assertEqual(self.slam_include(BURGER)['slam_params_file'], str(CONFIG / 'slam.yaml'))


class SlamWiringTests(unittest.TestCase):
    def test_mapping_launch_resolves_the_robot_before_starting_slam(self):
        text = (SIM / 'launch/mapping.launch.py').read_text()
        self.assertIn("slam_params_for(share/'config',robot)", text)
        self.assertIn("robot=LaunchConfiguration('robot').perform(context)", text)
        self.assertNotIn("share/'config/slam.yaml'", text)

    def test_mission_reads_the_selected_robots_slam_settings(self):
        text = (NAV / 'launch/mission.launch.py').read_text()
        self.assertIn("mapper=slam_parameters(slam_share/'config', robot['name'])", text)
        self.assertIn("float(mapper['minimum_travel_heading'])", text)
        self.assertNotIn("config/slam.yaml", text)

    def test_nothing_else_starts_slam_or_reads_the_shared_file_for_the_custom_robot(self):
        # navigation.launch.py and delivery_navigation.launch.py get SLAM through mapping.launch.py.
        for path in sorted((ROOT / 'ros2_ws/src').glob('*/launch/*.py')):
            text = path.read_text()
            if path.name != 'mapping.launch.py':
                self.assertNotIn('online_async_launch', text, path.name)
            self.assertNotIn('config/slam.yaml', text, path.name)
        # The two diagnostics that keep a copy of slam.yaml run the TurtleBot, whose file that is.
        for name in ('verify_corner_tracking.py', 'verify_start_transition.py'):
            text = (ROOT / 'simulation' / name).read_text()
            self.assertIn("share/'config/slam.yaml'", text)
            self.assertIn("'robot:=turtlebot3_burger'", text)

    def test_override_folder_and_yaml_dependency_are_installed(self):
        cmake = (SIM / 'CMakeLists.txt').read_text()
        self.assertRegex(cmake, r'install\(DIRECTORY[^)]*\bconfig\b[^)]*DESTINATION share/')
        self.assertIn('ament_python_install_package(${PROJECT_NAME})', cmake)
        self.assertTrue((SIM / 'config/slam_robots' / (CUSTOM + '.yaml')).is_file())
        self.assertIn('<exec_depend>python3-yaml</exec_depend>', (SIM / 'package.xml').read_text())


if __name__ == '__main__':
    unittest.main()
