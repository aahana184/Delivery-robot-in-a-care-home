#!/usr/bin/env python3
"""Scratch diagnostic: measure how far the mission node's clock lags the simulation.

The mission node stamps every /mission/events message with its own ROS clock
(seconds since its origin). We note the latest /clock time this probe has seen
when each event arrives. (receipt - stamp) is the node's origin plus its lag, so
its minimum over the run estimates the origin and the rest is lag.

Writes one JSON line per wall second: sim time, real-time factor, the largest
wall gap between /clock messages, the min/max (receipt - stamp) of events, and
the largest wall gap between /mission/state messages (one per mission tick).
"""
import json
import sys
import time

import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String
from carehome_interfaces.msg import DecisionEvent
from carehome_task_manager.node import durable_qos

out_path, limit = sys.argv[1], float(sys.argv[2])
rclpy.init()
node = rclpy.create_node('diag_probe')
sim = {'t': None, 'wall': None}
win = {'clock_gap': 0.0, 'diff_min': None, 'diff_max': None, 'events': 0, 'state_gap': 0.0}
last_state_wall = [None]
phase = [None]
out = open(out_path, 'w')


def on_clock(m):
    now = time.monotonic()
    if sim['wall'] is not None:
        win['clock_gap'] = max(win['clock_gap'], now - sim['wall'])
    sim['t'] = m.clock.sec + m.clock.nanosec / 1e9
    sim['wall'] = now


def on_event(m):
    if sim['t'] is None:
        return
    diff = sim['t'] - m.timestamp
    win['diff_min'] = diff if win['diff_min'] is None else min(win['diff_min'], diff)
    win['diff_max'] = diff if win['diff_max'] is None else max(win['diff_max'], diff)
    win['events'] += 1


def on_state(m):
    now = time.monotonic()
    if last_state_wall[0] is not None:
        win['state_gap'] = max(win['state_gap'], now - last_state_wall[0])
    last_state_wall[0] = now
    try:
        d = json.loads(m.data)
        p = d.get('phase')
        if 'origin' not in sim and d.get('clock_origin') is not None:
            sim['origin'] = d['clock_origin']
            out.write(json.dumps({'clock_origin': d['clock_origin']}) + '\n')
    except Exception:
        p = None
    if p != phase[0]:
        phase[0] = p
        out.write(json.dumps({'phase': p, 'wall': round(now - t0, 3), 'sim': sim['t']}) + '\n')


node.create_subscription(Clock, '/clock', on_clock, QoSProfile(depth=50, reliability=ReliabilityPolicy.BEST_EFFORT))
node.create_subscription(DecisionEvent, 'mission/events', on_event, durable_qos(100))
node.create_subscription(String, 'mission/state', on_state, durable_qos())

t0 = time.monotonic()
next_mark, last_sim = t0 + 1.0, None
while time.monotonic() - t0 < limit:
    rclpy.spin_once(node, timeout_sec=0.05)
    now = time.monotonic()
    if now >= next_mark:
        rtf = None if (last_sim is None or sim['t'] is None) else round((sim['t'] - last_sim) / (now - next_mark + 1.0), 3)
        out.write(json.dumps({'w': round(now - t0, 1), 'sim': sim['t'], 'rtf': rtf,
                              'clock_gap': round(win['clock_gap'], 3), 'events': win['events'],
                              'dmin': win['diff_min'], 'dmax': win['diff_max'],
                              'state_gap': round(win['state_gap'], 3), 'phase': phase[0]}) + '\n')
        out.flush()
        last_sim = sim['t']
        next_mark = now + 1.0
        win.update(clock_gap=0.0, diff_min=None, diff_max=None, events=0, state_gap=0.0)
out.close()
node.destroy_node()
rclpy.shutdown()
