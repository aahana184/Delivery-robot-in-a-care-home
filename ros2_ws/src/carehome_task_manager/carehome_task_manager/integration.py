"""Configuration and delivery handover rules, testable without ROS imports."""

from dataclasses import dataclass
import hashlib
import json
import math
import time

from task_manager import CostStatus, PathCost, TaskManager
from task_manager.models import nonempty_string, nonnegative_number


@dataclass(frozen=True)
class Destination:
    x: float
    y: float
    yaw: float
    cost: PathCost


class DestinationRegistry:
    def __init__(self, map_session_id, frame_id, poses, test_fixture=False, provenance=""):
        self.map_session_id = map_session_id
        self.frame_id = frame_id
        self.poses = poses
        self.test_fixture = test_fixture
        self.provenance = provenance
        self.fingerprint = ''

    @classmethod
    def from_file(cls, filename, *, allow_test_fixtures=False):
        if not filename:
            return cls("", "map", {})
        with open(filename, 'rb') as stream:
            content = stream.read()
        registry = cls.from_dict(json.loads(content), allow_test_fixtures=allow_test_fixtures)
        registry.fingerprint = hashlib.sha256(content).hexdigest()
        return registry

    @classmethod
    def from_dict(cls, data, *, allow_test_fixtures=False):
        fixture = data.get("test_fixture", False)
        if type(fixture) is not bool or (fixture and not allow_test_fixtures):
            raise ValueError("test coordinates require allow_test_fixtures=true")
        for key in ("map_session_id", "frame_id", "provenance"):
            if not nonempty_string(data.get(key)):
                raise ValueError(f"{key} must be a nonempty string")
        if data['frame_id'] != 'map':
            raise ValueError('destination poses must be in the map frame')
        poses = {}
        for name, pose in data["destinations"].items():
            if not nonempty_string(name):
                raise ValueError("destination labels must be nonempty")
            values = [pose[key] for key in ("x", "y", "yaw")]
            if any(isinstance(v, bool) or not isinstance(v, (int, float))
                   or not math.isfinite(v) for v in values):
                raise ValueError("coordinates must be finite numbers")
            if "path_cost" in pose:
                if not fixture:
                    raise ValueError("static path costs are supported only in test fixtures")
                cost = PathCost(CostStatus.KNOWN, pose["path_cost"])
            else:
                cost = PathCost(CostStatus.UNKNOWN)
            poses[name] = Destination(*values, cost)
        return cls(data["map_session_id"], data["frame_id"], poses,
                   fixture, data["provenance"])

    def get_cost(self, destination_id):
        pose = self.poses.get(destination_id)
        return pose.cost if pose is not None else PathCost(CostStatus.UNAVAILABLE)


class DeliverySession:
    """Receive mission grants; a lease never releases a reserved action goal."""

    def __init__(self, navigation, destinations, clock, run_id, *, policy=None,
                 lease_s=0.0, lease_clock=time.monotonic):
        if not nonnegative_number(lease_s):
            raise ValueError('lease_s must be finite nonnegative seconds')
        self.lease_s, self.lease_clock = lease_s, lease_clock
        self._renewed_at = None
        self.navigation = navigation
        self.destinations = destinations
        self.clock = clock
        self.manager = TaskManager(navigation, destinations, clock=clock, run_id=run_id, policy=policy)
        self.ready = False
        self.ownership_id = ""
        self.map_session_id = ""
        self._retired = set()
        self._last_timestamp = -1

    @property
    def quiescent(self):
        return self.manager.active is None

    def apply_readiness(self, *, run_id, timestamp, phase, ready, owner,
                        ownership_id, map_session_id, reason=""):
        if run_id != self.manager.run_id:
            raise ValueError("run_id does not match this node")
        if (not nonnegative_number(timestamp) or timestamp > self.clock()
                or timestamp < self._last_timestamp):
            raise ValueError("readiness timestamp is invalid, future or stale")
        if type(ready) is not bool or phase not in ("EXPLORING", "DELIVERING", "STOPPED"):
            raise ValueError("invalid readiness or phase")
        if ready:
            if owner != "DELIVERY" or phase != "DELIVERING":
                raise ValueError("delivery readiness requires DELIVERY/DELIVERING")
            if not map_session_id or map_session_id != self.destinations.map_session_id:
                raise ValueError("destination configuration belongs to another map session")
            if ownership_id in self._retired:
                raise ValueError("ownership grant has already been retired")
            if not self.ready or ownership_id != self.ownership_id:
                self.manager.set_readiness(True, ownership_id)
            if self.ownership_id and self.ownership_id != ownership_id:
                self._retired.add(self.ownership_id)
            self.ownership_id = ownership_id
            self.map_session_id = map_session_id
        else:
            if owner != "NONE":
                raise ValueError("revoke with owner=NONE; wait for quiescence before transfer")
            if self.ownership_id and ownership_id != self.ownership_id:
                raise ValueError("revocation does not identify the current grant")
            if self.map_session_id and map_session_id != self.map_session_id:
                raise ValueError("revocation does not identify the current map session")
            self.manager.set_readiness(False)
            if self.ownership_id:
                self._retired.add(self.ownership_id)
        self.ready = ready
        self._renewed_at = self.lease_clock() if ready else None
        self._last_timestamp = timestamp

    def replace_destinations(self, destinations):
        if self.ready or not self.quiescent:
            raise ValueError('reload requires revoked readiness and terminal navigation')
        if not isinstance(destinations, DestinationRegistry) or destinations.frame_id != 'map':
            raise ValueError('invalid map-frame destination registry')
        self.destinations = destinations
        self.manager._path_costs = destinations

    def dispatch(self):
        if (self.ready and self.lease_s and self._renewed_at is not None
                and self.lease_clock()-self._renewed_at >= self.lease_s):
            self.apply_readiness(run_id=self.manager.run_id, timestamp=self.clock(),
                                 phase='STOPPED', ready=False, owner='NONE',
                                 ownership_id=self.ownership_id,
                                 map_session_id=self.map_session_id,
                                 reason='mission readiness lease expired')
        self.manager.tick()
        if not self.ready or not self.navigation.available or not self.quiescent:
            return None
        if self.manager.policy.mode == "baseline" and not any(
                self.destinations.get_cost(r.destination_id).status != CostStatus.UNAVAILABLE
                for r in self.manager.pending):
            return None
        return self.manager.dispatch()
