"""Tiny 2D world for testing the controller without ROS or Gazebo."""

import math
from typing import List, Tuple

from wall_follower.controller import ScanData

Segment = Tuple[Tuple[float, float], Tuple[float, float]]

RANGE_MAX = 12.0
ROBOT_RADIUS = 0.17


def room(width: float, height: float) -> List[Segment]:
    """Rectangular room with corners at (0, 0) and (width, height)."""
    corners = [(0.0, 0.0), (width, 0.0), (width, height), (0.0, height)]
    return [(corners[i], corners[(i + 1) % 4]) for i in range(4)]


def raycast(x: float, y: float, angle: float, walls: List[Segment]) -> float:
    dx, dy = math.cos(angle), math.sin(angle)
    best = math.inf
    for (x1, y1), (x2, y2) in walls:
        ex, ey = x2 - x1, y2 - y1
        denom = dx * ey - dy * ex
        if abs(denom) < 1e-12:
            continue
        t = ((x1 - x) * ey - (y1 - y) * ex) / denom
        u = ((x1 - x) * dy - (y1 - y) * dx) / denom
        if t > 0.0 and 0.0 <= u <= 1.0:
            best = min(best, t)
    return best if best <= RANGE_MAX else math.inf


def make_scan(x: float, y: float, yaw: float, walls: List[Segment],
              n: int = 720, yaw_offset: float = 0.0) -> ScanData:
    """Full 360 degree scan; yaw_offset rotates the lidar relative to the robot."""
    inc = 2.0 * math.pi / n
    angle_min = -math.pi
    ranges = [raycast(x, y, yaw + angle_min + i * inc - yaw_offset, walls) for i in range(n)]
    return ScanData(ranges, angle_min, inc, 0.15, RANGE_MAX)


def distance_to_segment(x: float, y: float, seg: Segment) -> float:
    (x1, y1), (x2, y2) = seg
    ex, ey = x2 - x1, y2 - y1
    t = max(0.0, min(1.0, ((x - x1) * ex + (y - y1) * ey) / (ex * ex + ey * ey)))
    return math.hypot(x - (x1 + t * ex), y - (y1 + t * ey))
