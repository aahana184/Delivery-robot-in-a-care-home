"""Pure sensor/map checks; no simulator geometry or ground-truth inputs."""
import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'ros2_ws/src/carehome_simulation'))
from carehome_simulation.mapping_checks import occupancy_stats, scan_clearance, alignment_score, tf_owners


class MappingChecksTests(unittest.TestCase):
    def test_known_area_counts_observed_cells_not_grid_bounds(self):
        result=occupancy_stats([-1,0,100,50],2,2,.1)
        self.assertEqual(result['known_cells'],3)
        self.assertEqual(result['occupied_cells'],1)
        self.assertEqual(result['free_cells'],1)
        self.assertAlmostEqual(result['known_area_m2'],.03)
        with self.assertRaises(ValueError): occupancy_stats([0],2,2,.1)
        with self.assertRaises(ValueError): occupancy_stats([101],1,1,.1)

    def test_motion_guard_distinguishes_forward_and_turning_clearance(self):
        ranges=[math.inf]*360
        ranges[180]=.2
        self.assertEqual(scan_clearance(ranges,0,math.pi/180,.12,3.5),3.5)
        self.assertEqual(scan_clearance(ranges,0,math.pi/180,.12,3.5,turning=True),.2)
        ranges[359]=.3
        self.assertEqual(scan_clearance(ranges,0,math.pi/180,.12,3.5),.3)

    def test_missing_or_invalid_forward_scan_never_authorizes_motion(self):
        for ranges in ([],[math.nan]*360,[0]*360,[-math.inf]*360):
            with self.subTest(first=ranges[:1]), self.assertRaises(ValueError):
                scan_clearance(ranges,0,math.pi/180,.12,3.5)

    def test_alignment_checks_occupied_cells_with_map_origin(self):
        # Three-cell vertical wall at x=0.4 in map coordinates.
        data=[0,0,100]*3
        score=alignment_score(data,3,3,.2,0,0,[(.45,.1),(.45,.5),(2,2)],tolerance_cells=0)
        self.assertAlmostEqual(score,2/3)
        shifted=alignment_score(data,3,3,.2,1,1,[(1.45,1.1)],tolerance_cells=0)
        self.assertEqual(shifted,1)

    def test_alignment_uses_distance_not_a_square_neighbourhood(self):
        data=[0]*25
        data[2*5+2]=100
        self.assertEqual(alignment_score(data,5,5,.1,0,0,[(.05,.05)],tolerance_cells=2),0)


class TfOwnershipTests(unittest.TestCase):
    def test_same_node_name_does_not_hide_duplicate_edge_publishers(self):
        records=[{'parent':'map','child':'odom','gid':'a'},
                 {'parent':'map','child':'odom','gid':'b'}]
        with self.assertRaises(ValueError):
            tf_owners(records,{'a':'slam_toolbox','b':'slam_toolbox'},{('map','odom'):'slam_toolbox'})

    def test_unused_publisher_endpoint_is_not_a_competing_tf_owner(self):
        result=tf_owners([{'parent':'map','child':'odom','gid':'a'}],
                         {'a':'slam_toolbox','b':'slam_toolbox'}, {('map','odom'):'slam_toolbox'})
        self.assertEqual(result,{'map -> odom':'slam_toolbox'})

    def test_duplicate_publisher_outside_main_chain_is_also_rejected(self):
        records=[{'parent':'map','child':'odom','gid':'a'},
                 {'parent':'base_link','child':'wheel_left_link','gid':'b'},
                 {'parent':'base_link','child':'wheel_left_link','gid':'c'}]
        with self.assertRaises(ValueError):
            tf_owners(records,{'a':'slam_toolbox','b':'robot_state_publisher','c':'other'},
                      {('map','odom'):'slam_toolbox'})
