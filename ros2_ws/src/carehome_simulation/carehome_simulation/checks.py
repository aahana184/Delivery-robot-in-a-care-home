"""Reject nonphysical observations in the simulation smoke test."""

import math


def scan_statistics(ranges, range_min, range_max):
    usable = [float(value) for value in ranges
              if math.isfinite(value) and range_min <= value <= range_max]
    if len(ranges) < 180 or len(usable) < 20 or max(usable) - min(usable) < 0.2:
        raise ValueError("LiDAR must see varied wall distances within its physical range")
    return {"samples": len(ranges), "finite_returns": len(usable),
            "minimum_m": min(usable), "maximum_m": max(usable)}


def check_pose(z, qx, qy, qz, qw):
    if not all(math.isfinite(value) for value in (z, qx, qy, qz, qw)):
        raise ValueError("nonfinite ground-truth pose")
    if not -0.05 <= z <= 0.15:
        raise ValueError("robot is not resting on the floor")
    if abs(qx) > 0.15 or abs(qy) > 0.15:
        raise ValueError("robot has tipped")
    if abs(qx*qx + qy*qy + qz*qz + qw*qw - 1) > 0.05:
        raise ValueError("invalid orientation quaternion")
