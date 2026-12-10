"""Wall-following logic with no ROS dependencies, so it can be unit-tested anywhere.

Robot-frame angle convention (REP-103): 0 = forward, +pi/2 = left, -pi/2 = right.
"""

import math
from dataclasses import dataclass, field
from typing import List, Optional, Sequence

FIND_WALL = 'FIND_WALL'
FOLLOW_WALL = 'FOLLOW_WALL'
TURN_CORNER = 'TURN_CORNER'


@dataclass
class ScanData:
    ranges: Sequence[float]
    angle_min: float
    angle_increment: float
    range_min: float
    range_max: float


@dataclass
class Params:
    wall_side: str = 'right'
    target_distance: float = 0.5
    linear_speed: float = 0.15
    kp: float = 2.0
    kd: float = 0.4
    max_angular_speed: float = 1.0
    lookahead: float = 0.3
    # Angle between the perpendicular side ray and the forward-leaning side ray.
    ahead_ray_angle_deg: float = 45.0
    # Rays within +/- this window are median-filtered into one reading.
    ray_window_deg: float = 4.0
    front_window_deg: float = 10.0
    # Scan-frame angle that points at the robot's front (calibrate with lidar_probe).
    lidar_yaw_offset_deg: float = 0.0
    front_turn_distance: float = 0.55
    front_clear_distance: float = 0.9
    wall_angle_tolerance_deg: float = 10.0
    min_turn_angle_deg: float = 45.0
    turn_angular_speed: float = 0.6
    find_wall_distance: float = 1.0
    lost_wall_distance: float = 1.5
    # Nonzero arcs toward the wall side while searching; too large circles forever.
    find_wall_angular_speed: float = 0.0
    safety_distance: float = 0.2


@dataclass
class Command:
    linear: float
    angular: float
    state: str
    front: Optional[float] = None
    side: Optional[float] = None
    wall_distance: Optional[float] = None
    wall_angle: Optional[float] = None
    error: Optional[float] = None


def range_at(scan: ScanData, robot_angle: float, window: float,
             yaw_offset: float = 0.0) -> Optional[float]:
    """Median of valid ranges within +/- window of a robot-frame angle, or None."""
    n = len(scan.ranges)
    if n == 0 or scan.angle_increment == 0.0:
        return None
    scan_angle = robot_angle + yaw_offset
    full_circle = abs(scan.angle_increment) * n >= 2.0 * math.pi - 1e-3
    if full_circle:
        scan_angle = scan.angle_min + (scan_angle - scan.angle_min) % (2.0 * math.pi)
    center = round((scan_angle - scan.angle_min) / scan.angle_increment)
    half = max(0, int(round(window / abs(scan.angle_increment))))

    values: List[float] = []
    for i in range(center - half, center + half + 1):
        if full_circle:
            i %= n
        elif i < 0 or i >= n:
            continue
        r = scan.ranges[i]
        if math.isfinite(r) and scan.range_min <= r <= scan.range_max:
            values.append(r)
    if not values:
        return None
    values.sort()
    mid = len(values) // 2
    if len(values) % 2:
        return values[mid]
    return 0.5 * (values[mid - 1] + values[mid])


def wall_geometry(a: float, b: float, theta: float):
    """Wall angle and perpendicular distance from two rays on the same side.

    b is the perpendicular side ray; a is rotated theta toward the front.
    Returns (alpha, distance); alpha > 0 means heading away from the wall.
    """
    alpha = math.atan2(a * math.cos(theta) - b, a * math.sin(theta))
    return alpha, b * math.cos(alpha)


def _wrap(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


@dataclass
class WallFollower:
    params: Params = field(default_factory=Params)
    state: str = FIND_WALL
    _prev_error: Optional[float] = None
    _prev_time: Optional[float] = None
    _turn_last_yaw: Optional[float] = None
    _turn_accumulated: float = 0.0

    @property
    def side_sign(self) -> float:
        """+1 for a right wall (turn left to move away), -1 for a left wall."""
        return 1.0 if self.params.wall_side == 'right' else -1.0

    def _set_state(self, state: str, yaw: Optional[float]) -> None:
        if state == self.state:
            return
        self.state = state
        self._prev_error = None
        self._prev_time = None
        self._turn_accumulated = 0.0
        self._turn_last_yaw = yaw

    def update(self, scan: ScanData, t: float, yaw: Optional[float] = None) -> Command:
        p = self.params
        offset = math.radians(p.lidar_yaw_offset_deg)
        window = math.radians(p.ray_window_deg)
        theta = math.radians(p.ahead_ray_angle_deg)
        side_angle = -self.side_sign * math.pi / 2.0
        ahead_angle = side_angle + self.side_sign * theta

        front = range_at(scan, 0.0, math.radians(p.front_window_deg), offset)
        b = range_at(scan, side_angle, window, offset)
        a = range_at(scan, ahead_angle, window, offset)

        alpha = distance = None
        if a is not None and b is not None:
            alpha, distance = wall_geometry(a, b, theta)

        front_blocked = front is not None and front < p.front_turn_distance
        wall_found = distance is not None and distance < p.find_wall_distance
        wall_lost = distance is None or distance > p.lost_wall_distance

        if self.state == FIND_WALL:
            if front_blocked:
                self._set_state(TURN_CORNER, yaw)
            elif wall_found:
                self._set_state(FOLLOW_WALL, yaw)
        elif self.state == FOLLOW_WALL:
            if front_blocked:
                self._set_state(TURN_CORNER, yaw)
            elif wall_lost:
                self._set_state(FIND_WALL, yaw)
        elif self.state == TURN_CORNER:
            if yaw is not None and self._turn_last_yaw is not None:
                self._turn_accumulated += abs(_wrap(yaw - self._turn_last_yaw))
            self._turn_last_yaw = yaw
            turned_enough = (yaw is None
                             or self._turn_accumulated >= math.radians(p.min_turn_angle_deg))
            front_clear = front is None or front > p.front_clear_distance
            parallel = (alpha is not None
                        and abs(alpha) < math.radians(p.wall_angle_tolerance_deg))
            if turned_enough and front_clear and parallel:
                self._set_state(FOLLOW_WALL, yaw)

        cmd = Command(0.0, 0.0, self.state, front=front, side=b,
                      wall_distance=distance, wall_angle=alpha)

        if self.state == FIND_WALL:
            cmd.linear = p.linear_speed
            cmd.angular = -self.side_sign * p.find_wall_angular_speed
        elif self.state == TURN_CORNER:
            cmd.angular = self.side_sign * p.turn_angular_speed
        else:
            future = distance + p.lookahead * math.sin(alpha)
            error = p.target_distance - future
            d_error = 0.0
            if self._prev_error is not None and self._prev_time is not None:
                dt = t - self._prev_time
                if dt > 1e-6:
                    d_error = (error - self._prev_error) / dt
            self._prev_error = error
            self._prev_time = t
            cmd.error = p.target_distance - distance
            cmd.linear = p.linear_speed
            cmd.angular = self.side_sign * (p.kp * error + p.kd * d_error)

        if front is not None and front < p.safety_distance:
            cmd.linear = 0.0

        cmd.angular = max(-p.max_angular_speed, min(p.max_angular_speed, cmd.angular))
        return cmd
