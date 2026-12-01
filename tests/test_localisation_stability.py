"""Synthetic SE(2)/timestamp regressions, never simulation accuracy evidence."""
import math
import sys
import unittest
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'ros2_ws/src/carehome_navigation'))
from carehome_navigation.localisation import ScanLocalisation, compose, inverse

class ScanLocalisationTests(unittest.TestCase):
    def run_stream(self, origin=(0.,0.,0.), map_frame=(0.,0.,0.), jump=.0):
        stream=ScanLocalisation()
        result=[]
        for i in range(15):
            odom=(i*.3,math.sin(i*.2),i*.08)
            correction=(.04 if i>=3 else 0.,jump if i>=8 else 0.,.01 if i>=3 else 0.)
            corrected=compose(correction,odom)
            stream.accept(float(i),compose(map_frame,corrected),compose(origin,odom))
            result.append(stream.correction)
        return result
    def test_passive_odom_origin_translation_and_rotation_leave_decisions_unchanged(self):
        a=self.run_stream(jump=.12);b=self.run_stream((100.,-80.,1.8),jump=.12)
        for x,y in zip(a,b):
            for v,w in zip(x,y):self.assertAlmostEqual(v,w,places=11)
        self.assertGreater(math.dist(a[-1][:2],a[0][:2]),.1)
    def test_passive_map_origin_changes_rotate_vectors_but_not_stability_decisions(self):
        a=self.run_stream(jump=.12);b=self.run_stream(map_frame=(40.,90.,1.1),jump=.12)
        for x,y in zip(a,b):
            self.assertAlmostEqual(math.hypot(*x[:2]),math.hypot(*y[:2]),places=11)
            self.assertAlmostEqual(x[2],y[2],places=11)
    def test_normal_motion_after_small_pose_correction_adds_no_instability(self):
        a=self.run_stream()
        for x in a[4:]:
            for v,w in zip(x,a[3]):self.assertAlmostEqual(v,w,places=12)
    def test_gradual_corrections_accumulate_and_heading_does_not_wrap_away(self):
        feed=ScanLocalisation()
        for i in range(14):feed.accept(i,(i*.01,0.,i*.01),(0.,0.,0.))
        self.assertAlmostEqual(feed.correction[0],.13)
        self.assertAlmostEqual(feed.correction[2],.13)
    def test_exact_scan_pair_required_and_latest_tf_cannot_replace_it(self):
        feed=ScanLocalisation();self.assertFalse(feed.coherent((0.,0.,0.)))
        feed.accept(10.,(1.,0.,0.),(0.,0.,0.))
        self.assertTrue(feed.coherent((1.,0.,0.)))
        self.assertFalse(feed.coherent((0.,0.,0.)))
        # A held, committed correction is valid while raw scans remain fresh.
        self.assertTrue(feed.coherent((1.,0.,0.)))
        with self.assertRaises(ValueError):feed.accept(9.,(0.,0.,0.),(0.,0.,0.))
    def test_duplicate_is_ignored_and_same_scan_revision_is_detected(self):
        feed=ScanLocalisation();feed.accept(10.,(0.,0.,0.),(0.,0.,0.))
        self.assertFalse(feed.accept(10.,(0.,0.,0.),(0.,0.,0.)))
        self.assertTrue(feed.accept(10.,(.12,0.,0.),(0.,0.,0.)))
        self.assertAlmostEqual(feed.correction[0],.12)
    def test_invalid_sample_cannot_replace_committed_state(self):
        feed=ScanLocalisation();feed.accept(1.,(0.,0.,0.),(0.,0.,0.))
        with self.assertRaises(ValueError):feed.accept(2.,(math.nan,0.,0.),(0.,0.,0.))
        self.assertEqual(feed.stamp,1.)

class ScanPairingTests(unittest.TestCase):
    def test_tf_arriving_after_pose_is_retried_at_exact_scan_stamp(self):
        from carehome_navigation.localisation import ScanPoseBuffer
        b=ScanPoseBuffer();b.enqueue(10.,(1.,0.,0.));calls=[]
        def missing(t):calls.append(t);raise LookupError('TF late')
        self.assertEqual(b.drain(missing,10.),[])
        self.assertFalse(b.coherent((1.,0.,0.)))
        updates=b.drain(lambda t:(0.,0.,0.),10.2)
        self.assertEqual(updates,[(0.,0.,0.)]);self.assertEqual(calls,[10.])
        self.assertTrue(b.coherent((1.,0.,0.)))
    def test_all_corrections_are_observed_even_when_the_latest_returns_to_origin(self):
        from carehome_navigation.localisation import ScanPoseBuffer
        b=ScanPoseBuffer()
        for t,x in [(1.,0.),(2.,.12),(3.,0.)]:b.enqueue(t,(x,0.,0.))
        self.assertEqual([round(v[0],6) for v in b.drain(lambda t:(0.,0.,0.),3.)],[0.,.12,0.])
    def test_missing_or_stale_pair_fails_closed_without_latest_tf_substitution(self):
        from carehome_navigation.localisation import ScanPoseBuffer
        b=ScanPoseBuffer();b.enqueue(1.,(0.,0.,0.))
        self.assertEqual(b.drain(lambda t:(0.,0.,0.),7.),[])
        self.assertFalse(b.coherent((0.,0.,0.)))
        self.assertIn('stale',b.reason)

class RuntimePairingTests(unittest.TestCase):
    @unittest.skipUnless(sys.platform=='linux', 'Jazzy TF buffer requires Linux container')
    def test_node_pairs_committed_pose_with_interpolated_scan_time_tf(self):
        import rclpy
        from tf2_ros import Buffer
        from geometry_msgs.msg import TransformStamped,PoseWithCovarianceStamped
        from types import SimpleNamespace as S
        from carehome_navigation.localisation import ScanPoseBuffer
        from carehome_navigation.mission_node import MissionNode
        rclpy.init()
        try:
            tf=Buffer()
            for sec,x in [(9,1.),(11,3.)]:
                t=TransformStamped();t.header.frame_id='odom';t.child_frame_id='base_footprint'
                t.header.stamp.sec=sec;t.transform.translation.x=x;t.transform.rotation.w=1.
                tf.set_transform(t,'synthetic-scan-time-test')
            stub=S(tf=tf,localisation=ScanPoseBuffer(),_planar_pose=MissionNode._planar_pose)
            m=PoseWithCovarianceStamped();m.header.frame_id='map';m.header.stamp.sec=10
            m.pose.pose.position.x=3.;m.pose.pose.orientation.w=1.
            MissionNode._slam_pose(stub,m)
            self.assertEqual(stub.localisation.drain(lambda stamp:MissionNode._scan_odom_pose(stub,stamp),10.),[(0.,0.,0.)])
            self.assertAlmostEqual(stub.localisation.estimate.odom_pose[0],2.)
            self.assertTrue(stub.localisation.coherent((1.,0.,0.)))
            m.header.frame_id='laser';MissionNode._slam_pose(stub,m)
            self.assertFalse(stub.localisation.coherent((1.,0.,0.)))
        finally:rclpy.shutdown()
