#!/usr/bin/env python3
"""Scratch test harness: stands in for the operator's RViz '2D Goal Pose' clicks.

For each room it runs the real label_destination tool and publishes a /goal_pose
at the fixture room coordinates every few seconds until the tool accepts it
(the tool itself refuses labels that are not valid in the live map).
"""
import json, subprocess, sys, time
import rclpy
from geometry_msgs.msg import PoseStamped

label_file, robot, start_after = sys.argv[1], sys.argv[2], float(sys.argv[3])
fixture = json.load(open('/workspaces/Robot-carehome/ros2_ws/src/carehome_navigation/config/carehome_destinations.json'))['destinations']
rclpy.init()
node = rclpy.create_node('operator_stand_in')
pub = node.create_publisher(PoseStamped, '/goal_pose', 10)
time.sleep(start_after)
for room in ('room_1', 'room_2', 'room_3'):
    tool = subprocess.Popen(['ros2', 'run', 'carehome_navigation', 'label_destination', '--robot', robot,
                             '--room', room, '--file', label_file])
    began = time.monotonic(); tries = 0
    while tool.poll() is None and time.monotonic() - began < 1200:
        time.sleep(4)
        msg = PoseStamped(); msg.header.frame_id = 'map'; msg.header.stamp = node.get_clock().now().to_msg()
        msg.pose.position.x = fixture[room]['x']; msg.pose.position.y = fixture[room]['y']; msg.pose.orientation.w = 1.0
        pub.publish(msg); tries += 1
    if tool.poll() is None:
        tool.terminate()
    print(json.dumps({'operator': room, 'labelled': tool.returncode == 0, 'clicks': tries,
                      'after_s': round(time.monotonic() - began)}), flush=True)
node.destroy_node(); rclpy.shutdown()
