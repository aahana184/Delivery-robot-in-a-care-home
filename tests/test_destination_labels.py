"""Operator labels on synthetic live maps; no simulator coordinates."""
import json
from pathlib import Path
import sys
import tempfile
import unittest
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'ros2_ws/src/carehome_navigation'))
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'ros2_ws/src/carehome_task_manager'))
from carehome_navigation.labels import readiness_margin_problem, save_label
from tests.test_exploration import room


class LabelTests(unittest.TestCase):
    def test_labels_are_map_session_bound_and_preserve_other_current_labels(self):
        with tempfile.TemporaryDirectory() as directory:
            target = Path(directory)/'labels.json'
            save_label(target, 'session', room(), 'room_1', (0.8, 1.0, 0.5))
            save_label(target, 'session', room(), 'room_2', (1.1, 1.0, 0))
            data = json.loads(target.read_text())
            self.assertFalse(data['test_fixture'])
            self.assertEqual(data['frame_id'], 'map')
            self.assertEqual(set(data['destinations']), {'room_1', 'room_2'})
            save_label(target, 'new-session', room(), 'room_3', (1.1, 1.0, 0))
            self.assertEqual(set(json.loads(target.read_text())['destinations']), {'room_3'})

    def test_labels_readiness_would_reject_are_flagged(self):
        # 0.5 m from the west wall: clear at the TurtleBot's 0.22 m (so save_label
        # accepts it) but not at 0.22 + 0.2 m, which readiness requires.
        with tempfile.TemporaryDirectory() as directory:
            save_label(Path(directory)/'labels.json', 'session', room(), 'room_1', (0.5, 1.0, 0))
        problem = readiness_margin_problem(room(), (0.5, 1.0, 0), 0.22, 0.2)
        self.assertIn('0.42 m', problem)
        self.assertIsNone(readiness_margin_problem(room(), (1.0, 1.0, 0), 0.22, 0.2))

    def test_unknown_or_obstacle_pose_never_updates_file(self):
        with tempfile.TemporaryDirectory() as directory:
            target = Path(directory)/'labels.json'
            for pose in ((1.95, 1.0, 0), (0.01, 0.01, 0), (float('nan'), 0, 0)):
                with self.assertRaises(ValueError):
                    save_label(target, 'session', room(), 'room', pose)
                self.assertFalse(target.exists())

class DestinationSnapshotTests(unittest.TestCase):
    def test_loaded_registry_identifies_the_exact_bytes_used_for_navigation(self):
        import hashlib
        from carehome_task_manager.integration import DestinationRegistry
        with tempfile.TemporaryDirectory() as directory:
            target = Path(directory)/'labels.json'
            save_label(target, 'session', room(), 'room_1', (0.8, 1, 0))
            expected = hashlib.sha256(target.read_bytes()).hexdigest()
            registry = DestinationRegistry.from_file(target)
            self.assertEqual(registry.fingerprint, expected)
            target.write_text('{}')
            self.assertEqual(registry.fingerprint, expected)
            self.assertEqual(registry.poses['room_1'].x, 0.8)
