import argparse
import csv
import json
import math
from pathlib import Path
from collections import deque

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.duration import Duration
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy

from tf2_msgs.msg import TFMessage
from nav_msgs.msg import Path as NavPath
from tf2_ros import Buffer, TransformListener, TransformException

from action_msgs.msg import GoalStatusArray, GoalStatus
from rclpy.qos import DurabilityPolicy
from robot_footprint import resolve_robot
BASE_DIR = Path(__file__).resolve().parent


def quaternion_to_yaw(q):
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y ** 2 + q.z ** 2)
    )


def timestamp(stamp):
    return stamp.sec + stamp.nanosec / 1e9


def recording_problems(sample_count, matched_count, plan_count):
    """List what is missing from a recording (empty list means all good)."""
    problems = []

    if sample_count > 0 and matched_count == 0:
        problems.append(
            "no estimated pose was recorded (map -> base_footprint TF "
            "never matched). Is SLAM or localisation running?"
        )

    if plan_count == 0:
        problems.append(
            "no plan was recorded on /plan. "
            "Was a navigation goal sent while recording?"
        )

    return problems


class TrajectoryRecorder(Node):

    def __init__(self, output_dir):
        super().__init__(
            "trajectory_recorder",
            parameter_overrides=[
                Parameter("use_sim_time", value=True)
            ]
        )

        self.tf_buffer = Buffer(
            cache_time=Duration(seconds=30.0)
        )
        self.tf_listener = TransformListener(
            self.tf_buffer, self
        )

        self.pending = deque()
        self.last_sample = None
        self.last_received_time = None
        self.time_reset_detected = False
        self.sample_count = 0
        self.matched_count = 0
        self.unmatched_count = 0
        self.plan_count = 0

        self.trajectory_file = (
            output_dir / "trajectory.csv"
        ).open("w", newline="")

        self.plan_file = (
            output_dir / "planned_paths.jsonl"
        ).open("w")

        self.writer = csv.writer(self.trajectory_file)

        self.writer.writerow([
            "sim_time",
            "actual_x",
            "actual_y",
            "actual_yaw",
            "estimated_x",
            "estimated_y",
            "estimated_yaw",
            "tf_matched"
        ])

        ground_truth_qos = QoSProfile(
            depth=100,
            reliability=ReliabilityPolicy.BEST_EFFORT
        )

        self.create_subscription(
            TFMessage,
            "/simulation/ground_truth",
            self.ground_truth_callback,
            ground_truth_qos
        )

        self.create_subscription(
            NavPath,
            "/plan",
            self.plan_callback,
            10
        )
        self.goal_statuses = {}

        self.events_file = (output_dir / "navigation_events.jsonl").open("w")

        status_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL
        )

        self.create_subscription(
            GoalStatusArray,
            "/navigate_to_pose/_action/status",
            self.status_callback,
            status_qos
        )
        self.create_timer(0.1, self.process_samples)

        self.get_logger().info(
            f"Recording data to {output_dir}"
        )
    def status_callback(self, msg):
        for goal in msg.status_list:
            goal_id = bytes(goal.goal_info.goal_id.uuid).hex()
            status = goal.status

            if self.goal_statuses.get(goal_id) == status:
                continue

            self.goal_statuses[goal_id] = status

            event = {
                "goal_id": goal_id,
                "status": status,
                "goal_stamp": timestamp(goal.goal_info.stamp),
                "received_sim_time": (
                    self.get_clock().now().nanoseconds / 1e9
                )
            }

            self.events_file.write(json.dumps(event) + "\n")
            self.events_file.flush()

            self.get_logger().info(
                f"Navigation status: {status}"
            )
    def ground_truth_callback(self, msg):

        for transform in msg.transforms:

            if transform.child_frame_id != "carehome_robot":
                continue

            if transform.header.frame_id != "carehome":
                continue

            t = timestamp(transform.header.stamp)

            if self.last_received_time is not None:
                if t < self.last_received_time:
                    self.time_reset_detected = True

                    message = (
                        "Simulation time moved backwards: "
                        f"{self.last_received_time:.3f}s -> {t:.3f}s. "
                        "Recording aborted to prevent invalid data."
                    )

                    self.get_logger().error(message)
                    raise RuntimeError(message)

            self.last_received_time = t

            # Record approximately 10 samples per simulation second.
            if self.last_sample is not None:
                if t - self.last_sample < 0.099:
                    continue

            self.last_sample = t
            self.pending.append(transform)
            self.sample_count += 1

    def process_samples(self, force=False):

        now = self.get_clock().now().nanoseconds / 1e9

        while self.pending:

            transform = self.pending[0]
            t = timestamp(transform.header.stamp)

            actual = transform.transform

            try:
                if self.time_reset_detected:
                    raise TransformException(
                        "TF matching disabled after time reset"
                    )

                estimated = self.tf_buffer.lookup_transform(
                    "map",
                    "base_footprint",
                    Time.from_msg(transform.header.stamp)
                ).transform

                estimated_values = [
                    estimated.translation.x,
                    estimated.translation.y,
                    quaternion_to_yaw(estimated.rotation)
                ]

                matched = 1
                self.matched_count += 1

            except TransformException:

                # Allow time for the matching TF data to arrive.
                if not force and now - t < 2.0:
                    break

                estimated_values = ["", "", ""]
                matched = 0
                self.unmatched_count += 1

            self.writer.writerow([
                t,
                actual.translation.x,
                actual.translation.y,
                quaternion_to_yaw(actual.rotation),
                *estimated_values,
                matched
            ])

            self.pending.popleft()

        self.trajectory_file.flush()

    def plan_callback(self, msg):

        self.plan_count += 1

        plan = {
            "plan_id": self.plan_count,
            "sim_time": timestamp(msg.header.stamp),
            "received_sim_time":
                self.get_clock().now().nanoseconds / 1e9,
            "frame_id": msg.header.frame_id,
            "points": [
                [
                    pose.pose.position.x,
                    pose.pose.position.y
                ]
                for pose in msg.poses
            ]
        }

        self.plan_file.write(json.dumps(plan) + "\n")
        self.plan_file.flush()

        self.get_logger().info(
            f"Recorded plan {self.plan_count}: "
            f"{len(msg.poses)} points"
        )

    def close(self):

        self.process_samples(force=True)

        self.trajectory_file.close()
        self.plan_file.close()
        self.events_file.close()

        if self.time_reset_detected:
            print("\nRecording aborted: simulation time moved backwards.")
            print("Partial data preserved. Do not use as a completed trial.")
        elif self.sample_count == 0:
            print("\nRecording unsuccessful: no ground-truth samples collected.")
            print("Do not use this recording as a completed trial.")
        else:
            problems = recording_problems(
                self.sample_count, self.matched_count, self.plan_count
            )

            if problems:
                print("\nWARNING: recording finished, but it is incomplete:")
                for problem in problems:
                    print(f"  - {problem}")
                print("Do not use this recording as a completed trial.")
            else:
                print("\nRecording complete")
        print(f"Ground-truth samples: {self.sample_count}")
        print(f"Matched pose samples: {self.matched_count}")
        print(f"Unmatched pose samples: {self.unmatched_count}")
        print(f"Planned paths: {self.plan_count}")


def main():

    parser = argparse.ArgumentParser()
    parser.add_argument("--trial", required=True)
    parser.add_argument(
        "--robot",
        choices=[
            "carehome_delivery_robot",
            "turtlebot3_burger"
        ],
        default=None,
        help="Robot being recorded. If not given, CAREHOME_ROBOT is used, "
             "then the default in robots.json."
    )
    args = parser.parse_args()

    robot, robot_source = resolve_robot(args.robot)
    print(f"Recording robot: {robot} (from {robot_source})")

    output_dir = BASE_DIR / "data" / args.trial
    output_dir.mkdir(parents=True, exist_ok=False)
    metadata = {
        "trial": args.trial,
        "robot": robot,
        "robot_source": robot_source
    }

    with (output_dir / "metadata.json").open("w") as file:
        json.dump(metadata, file, indent=4)

    rclpy.init()
    recorder = TrajectoryRecorder(output_dir)

    try:
        rclpy.spin(recorder)

    except KeyboardInterrupt:
        pass

    finally:
        recorder.close()
        recorder.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()