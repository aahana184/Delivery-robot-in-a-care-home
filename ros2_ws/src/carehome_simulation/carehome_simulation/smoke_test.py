"""Check real simulation movement, stop, sensors, TF and stability without Nav2."""

import json
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformListener

from .checks import check_pose, scan_statistics


def xy(pose):
    return (pose.x, pose.y)


def distance(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


class SimulationProbe(Node):
    def __init__(self):
        super().__init__("simulation_smoke_test", parameter_overrides=[
            Parameter("use_sim_time", Parameter.Type.BOOL, True)])
        self.scan = None
        self.odom = None
        self.truth = None
        self.sim_time = 0.0
        self.truth_samples = []
        self.counts = [0, 0, 0]
        self.truth_stamp = 0.0
        self.create_subscription(LaserScan, "/scan", self._scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, "/odom", self._odom, 10)
        self.create_subscription(Clock, "/clock", self._clock_message, qos_profile_sensor_data)
        self.create_subscription(TFMessage, "/simulation/ground_truth", self._truth, 10)
        self.publisher = self.create_publisher(Twist, "/cmd_vel", 10)
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)

    def _scan(self, message):
        self.scan = message
        self.counts[0] += 1

    def _odom(self, message):
        self.odom = message
        self.counts[1] += 1

    def _clock_message(self, message):
        self.sim_time = message.clock.sec + message.clock.nanosec / 1e9

    def _truth(self, message):
        for transform in message.transforms:
            if transform.child_frame_id == "carehome_robot":
                self.counts[2] += 1
                stamp = transform.header.stamp
                self.truth_stamp = stamp.sec + stamp.nanosec / 1e9
                self.truth = transform.transform
                self.truth_samples.append(self.truth)

    def command(self, linear=0.0, angular=0.0):
        message = Twist()
        message.linear.x = float(linear)
        message.angular.z = float(angular)
        self.publisher.publish(message)


def main(args=None):
    rclpy.init(args=args)
    node = SimulationProbe()
    deadline = time.monotonic() + 150
    last_command = 0.0

    def until(condition, command=(0.0, 0.0)):
        nonlocal last_command
        while rclpy.ok() and not condition():
            if time.monotonic() > deadline:
                raise RuntimeError("simulation smoke timed out waiting for motion/sensors/clock/ground truth")
            if time.monotonic() - last_command >= 0.1:
                node.command(*command)
                last_command = time.monotonic()
            rclpy.spin_once(node, timeout_sec=0.05)
        if not rclpy.ok():
            raise RuntimeError("ROS shut down during simulation check")

    def run_for(seconds, command=(0.0, 0.0)):
        start = node.sim_time
        counts = node.counts.copy()
        until(lambda: node.sim_time - start >= seconds, command)
        if any(after - before < 2 for before, after in zip(counts, node.counts)):
            raise RuntimeError("scan, odometry or ground truth stopped publishing")
        stamps = [node.scan.header.stamp, node.odom.header.stamp]
        times = [stamp.sec + stamp.nanosec / 1e9 for stamp in stamps]
        times.append(node.truth_stamp)
        if any(stamp <= start or abs(node.sim_time - stamp) > 1 for stamp in times):
            raise RuntimeError("sensor/ground-truth timestamps are stale or not simulation time")

    try:
        until(lambda: node.scan is not None and node.odom is not None
              and node.truth is not None and node.sim_time > 0
              and node.publisher.get_subscription_count() > 0)
        run_for(2)
        if len(node.truth_samples) < 10:
            raise RuntimeError("insufficient ground-truth observations for a stability check")
        for pose in node.truth_samples[-20:]:
            q = pose.rotation
            check_pose(pose.translation.z, q.x, q.y, q.z, q.w)
        if node.scan.header.frame_id != "base_scan":
            raise RuntimeError("unexpected LiDAR frame: " + node.scan.header.frame_id)
        scan = scan_statistics(node.scan.ranges, node.scan.range_min, node.scan.range_max)
        if node.odom.header.frame_id != "odom" or node.odom.child_frame_id != "base_footprint":
            raise RuntimeError("odometry frame contract violated")
        node.tf.lookup_transform("odom", "base_scan", Time())
        node.tf.lookup_transform("base_footprint", "base_link", Time())

        initial_odom = xy(node.odom.pose.pose.position)
        initial_truth = xy(node.truth.translation)
        run_for(3, (0.15, 0.0))
        node.command()
        moved_odom = distance(initial_odom, xy(node.odom.pose.pose.position))
        moved_truth = distance(initial_truth, xy(node.truth.translation))
        if moved_odom < 0.2 or moved_truth < 0.2:
            raise RuntimeError("velocity commands did not physically move the robot")
        run_for(1)
        stopped = xy(node.truth.translation)
        run_for(1)
        drift = distance(stopped, xy(node.truth.translation))
        if drift > 0.02 or abs(node.odom.twist.twist.linear.x) > 0.02:
            raise RuntimeError("zero velocity did not stop the robot")
        for pose in node.truth_samples[-20:]:
            q = pose.rotation
            check_pose(pose.translation.z, q.x, q.y, q.z, q.w)
        stamp = node.odom.header.stamp.sec + node.odom.header.stamp.nanosec / 1e9
        if stamp <= 0 or abs(node.sim_time - stamp) > 1:
            raise RuntimeError("odometry timestamps do not follow simulation time")
        print(json.dumps({
            "mode": "Gazebo simulation smoke", "passed": True,
            "sim_time_s": node.sim_time, "lidar": scan,
            "odometry_distance_m": moved_odom, "ground_truth_distance_m": moved_truth,
            "stopped_drift_m": drift, "height_m": node.truth.translation.z,
            "tf": "odom -> base_footprint -> base_link -> base_scan",
            "ground_truth_topic": "/simulation/ground_truth (diagnostic only)",
        }, sort_keys=True))
    finally:
        for _ in range(3):
            node.command()
            rclpy.spin_once(node, timeout_sec=0.05)
        node.destroy_node()
        rclpy.try_shutdown()
