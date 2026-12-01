"""Mission readiness checks with ROS-clock stamps and steady-clock watchdogs."""
import math


class NavigationHealth:
    nodes = ('controller_server', 'planner_server', 'behavior_server',
             'velocity_smoother', 'collision_monitor', 'bt_navigator', 'slam_toolbox')

    def __init__(self, max_age_s=5.0):
        self.max_age_s = max_age_s
        self.observations = {}
        self.states = {}
        self.authorities = set()
        self.last_clock = None
        self.clock_advanced_at = None
        self.fault = ''

    def observe(self, topic, stamp, received):
        self.observations[topic] = (stamp, received)

    def lifecycle(self, node, state, received):
        self.states[node] = (state, received)

    def transform_owner(self, authority):
        self.authorities.add(authority)
        if len(self.authorities) > 1:
            self.fault = 'multiple map-to-odom TF publishers; reconcile before restart'

    def observe_tf_record(self, record):
        if not isinstance(record, dict) or (record.get('parent'), record.get('child')) != ('map', 'odom'):
            return False
        gid = record.get('gid')
        if not isinstance(gid, str) or len(gid) not in (32, 48):
            return False
        try:
            bytes.fromhex(gid)
        except ValueError:
            return False
        self.transform_owner(gid)
        return True

    def clock(self, now, steady):
        if not math.isfinite(now) or (self.last_clock is not None and now < self.last_clock):
            self.fault = 'ROS clock reset or invalid; restart with a new map session'
        if self.last_clock is None or now > self.last_clock:
            self.clock_advanced_at = steady
        self.last_clock = now

    def check(self, now, steady):
        if self.fault:
            return self.fault
        if (not now or self.clock_advanced_at is None or steady-self.clock_advanced_at > 3.0):
            return 'ROS clock unavailable or paused'
        if len(self.authorities) != 1:
            return 'map-to-odom TF publisher not observed'
        for topic in ('map', 'scan', 'odom', 'tf', 'delivery'):
            stamp, received = self.observations.get(topic, (-math.inf, -math.inf))
            if (not math.isfinite(stamp) or not -0.5 <= now-stamp <= self.max_age_s
                    or steady-received > self.max_age_s):
                return (topic+' missing, stale or future-dated '
                        '(stamp_age_s=%.3f, received_age_s=%.3f)' %
                        (now-stamp, steady-received))
        for node in self.nodes:
            state, received = self.states.get(node, (0, -math.inf))
            if state != 3 or steady-received > self.max_age_s:
                return node+' lifecycle not active/fresh'
        return ''
