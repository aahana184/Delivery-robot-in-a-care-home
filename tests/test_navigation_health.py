"""Synthetic freshness/authority checks; do not establish runtime TF ownership."""
from pathlib import Path
import sys
import unittest
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'ros2_ws/src/carehome_navigation'))
from carehome_navigation.health import NavigationHealth


class HealthTests(unittest.TestCase):
    def configured(self):
        health = NavigationHealth()
        for topic in ('map', 'scan', 'odom', 'tf', 'delivery'):
            health.observe(topic, 10, 10)
        for node in health.nodes:
            health.lifecycle(node, 3, 10)
        health.transform_owner('slam')
        health.clock(10, 10)
        return health

    def test_fresh_sensors_active_nav2_and_single_tf_owner_are_required(self):
        health = self.configured()
        self.assertEqual(health.check(10, 10), '')
        health.lifecycle('collision_monitor', 2, 10)
        self.assertIn('collision_monitor', health.check(10, 10))

    def test_stale_or_future_sensor_stamps_fail_closed(self):
        health = self.configured()
        health.observe('scan', 20, 10)
        self.assertIn('scan', health.check(10, 10))
        health.observe('scan', 1, 10)
        self.assertIn('scan', health.check(10, 10))

    def test_freshness_fault_reports_stamp_and_reception_ages(self):
        health = self.configured()
        health.observe('odom', 11, 9.5)
        reason = health.check(10, 10)
        self.assertIn('stamp_age_s=-1.000', reason)
        self.assertIn('received_age_s=0.500', reason)

    def test_duplicate_map_odom_authority_is_a_sticky_fault(self):
        health = self.configured()
        health.transform_owner('amcl')
        self.assertIn('multiple', health.check(10, 10))

    def test_clock_reset_is_sticky_and_pause_expires_health(self):
        health = self.configured()
        health.clock(9, 11)
        health.clock(11, 12)
        self.assertIn('clock', health.check(11, 12))
        health = self.configured()
        self.assertIn('clock', health.check(10, 14))

class TfRecordTests(unittest.TestCase):
    def test_cpp_observer_records_preserve_authority_check_without_python_metadata(self):
        health = NavigationHealth()
        self.assertFalse(health.observe_tf_record({'parent': 'odom', 'child': 'base_footprint', 'gid': '01'*24}))
        self.assertTrue(health.observe_tf_record({'parent': 'map', 'child': 'odom', 'gid': '01'*24}))
        self.assertEqual(len(health.authorities), 1)
        health.observe_tf_record({'parent': 'map', 'child': 'odom', 'gid': '02'*24})
        self.assertIn('multiple', health.fault)

    def test_malformed_records_do_not_authorize_navigation(self):
        health = NavigationHealth()
        for record in ({}, {'parent':'map','child':'odom','gid':''},
                       {'parent':'map','child':'odom','gid':'invalid'}, None):
            self.assertFalse(health.observe_tf_record(record))
        self.assertEqual(health.authorities, set())

class RmwGidSizeTests(unittest.TestCase):
    def test_jazzy_fastdds_16_byte_gid_is_accepted(self):
        health = NavigationHealth()
        self.assertTrue(health.observe_tf_record({'parent':'map','child':'odom','gid':'01'*16}))
        self.assertEqual(len(health.authorities),1)
