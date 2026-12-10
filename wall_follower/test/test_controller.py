import math

import pytest

from fake_world import ROBOT_RADIUS, distance_to_segment, make_scan, room
from wall_follower.controller import (
    FIND_WALL, FOLLOW_WALL, TURN_CORNER, Params, ScanData, WallFollower, range_at,
    wall_geometry,
)

LONG_WALL = [((-50.0, 0.0), (50.0, 0.0))]


def simulate(walls, x, y, yaw, params=None, duration=60.0, dt=0.1):
    """Unicycle simulation with one control step of latency, like a real robot."""
    follower = WallFollower(params or Params())
    pending = (0.0, 0.0)
    log = []
    t = 0.0
    while t < duration:
        cmd = follower.update(make_scan(x, y, yaw, walls), t, yaw)
        v, w = pending
        pending = (cmd.linear, cmd.angular)
        x += v * math.cos(yaw) * dt
        y += v * math.sin(yaw) * dt
        yaw = math.atan2(math.sin(yaw + w * dt), math.cos(yaw + w * dt))
        clearance = min(distance_to_segment(x, y, s) for s in walls)
        log.append((t, x, y, yaw, cmd, clearance))
        t += dt
    return log


def settled_errors(log, settle_time=4.0):
    errors = []
    follow_start = None
    for t, _, _, _, cmd, _ in log:
        if cmd.state != FOLLOW_WALL:
            follow_start = None
            continue
        if follow_start is None:
            follow_start = t
        if t - follow_start >= settle_time and cmd.error is not None:
            errors.append(abs(cmd.error))
    return errors


def completed_corners(log):
    count = 0
    prev = None
    for *_, cmd, _ in log:
        if prev == TURN_CORNER and cmd.state == FOLLOW_WALL:
            count += 1
        prev = cmd.state
    return count


def test_range_at_reads_side_wall():
    scan = make_scan(0.0, 0.6, 0.0, LONG_WALL)
    assert range_at(scan, -math.pi / 2, math.radians(3)) == pytest.approx(0.6, abs=1e-3)


def test_range_at_ignores_invalid_readings():
    ranges = [math.inf, float('nan'), 0.05, 1.0, 1.2, 50.0]
    scan = ScanData(ranges, -0.05, 0.02, 0.15, 12.0)
    assert range_at(scan, 0.0, 0.06) == pytest.approx(1.1)


def test_range_at_returns_none_when_no_valid_rays():
    scan = ScanData([math.inf] * 10, -0.1, 0.02, 0.15, 12.0)
    assert range_at(scan, 0.0, 0.05) is None


def test_range_at_applies_lidar_yaw_offset():
    offset = math.pi / 2
    scan = make_scan(0.0, 0.6, 0.0, LONG_WALL, yaw_offset=offset)
    assert range_at(scan, -math.pi / 2, math.radians(3), offset) == pytest.approx(0.6, abs=1e-3)


@pytest.mark.parametrize('heading_deg', [-20.0, 0.0, 15.0])
def test_wall_geometry_recovers_angle_and_distance(heading_deg):
    theta = math.radians(45)
    yaw = math.radians(heading_deg)
    scan = make_scan(0.0, 0.5, yaw, LONG_WALL)
    w = math.radians(1)
    b = range_at(scan, -math.pi / 2, w)
    a = range_at(scan, -math.pi / 2 + theta, w)
    alpha, distance = wall_geometry(a, b, theta)
    assert alpha == pytest.approx(yaw, abs=math.radians(1))
    assert distance == pytest.approx(0.5, abs=0.01)


def test_steers_away_when_too_close_to_right_wall():
    follower = WallFollower(Params(), state=FOLLOW_WALL)
    cmd = follower.update(make_scan(0.0, 0.3, 0.0, LONG_WALL), 0.0, 0.0)
    assert cmd.angular > 0.0


def test_steers_toward_when_too_far_from_left_wall():
    follower = WallFollower(Params(wall_side='left'), state=FOLLOW_WALL)
    cmd = follower.update(make_scan(0.0, -0.8, 0.0, LONG_WALL), 0.0, 0.0)
    assert cmd.angular > 0.0


def test_starts_turning_when_front_blocked():
    walls = room(5.0, 4.0)
    follower = WallFollower(Params(), state=FOLLOW_WALL)
    cmd = follower.update(make_scan(4.5, 0.5, 0.0, walls), 0.0, 0.0)
    assert cmd.state == TURN_CORNER
    assert cmd.linear == 0.0
    assert cmd.angular > 0.0


def test_lost_wall_goes_back_to_find_wall():
    follower = WallFollower(Params(), state=FOLLOW_WALL)
    cmd = follower.update(make_scan(0.0, 0.0, 0.0, []), 0.0, 0.0)
    assert cmd.state == FIND_WALL


@pytest.mark.parametrize('start_distance', [0.3, 0.8])
def test_converges_on_straight_wall(start_distance):
    log = simulate(LONG_WALL, 0.0, start_distance, 0.0, duration=40.0)
    errors = settled_errors(log, settle_time=15.0)
    assert errors, 'never settled into FOLLOW_WALL'
    assert sum(errors) / len(errors) < 0.02
    assert min(c for *_, c in log) > ROBOT_RADIUS


@pytest.mark.parametrize('start', [
    (2.5, 0.5, 0.0),
    (1.0, 2.0, -math.pi / 2),
    (4.0, 3.0, math.pi),
    (2.5, 2.0, math.radians(30)),
])
def test_room_laps_without_collision(start):
    log = simulate(room(5.0, 4.0), *start, duration=200.0)
    errors = settled_errors(log)
    assert min(c for *_, c in log) > ROBOT_RADIUS + 0.05
    assert completed_corners(log) >= 6
    assert sum(errors) / len(errors) < 0.05


def test_room_laps_following_left_wall():
    log = simulate(room(5.0, 4.0), 2.5, 3.5, 0.0, Params(wall_side='left'), duration=200.0)
    assert min(c for *_, c in log) > ROBOT_RADIUS + 0.05
    assert completed_corners(log) >= 6


def test_turn_without_odometry_still_completes():
    walls = room(5.0, 4.0)
    follower = WallFollower(Params())
    x, y, yaw = 2.5, 0.5, 0.0
    corners = 0
    prev = None
    clearance = math.inf
    for i in range(1500):
        cmd = follower.update(make_scan(x, y, yaw, walls), i * 0.1, None)
        x += cmd.linear * math.cos(yaw) * 0.1
        y += cmd.linear * math.sin(yaw) * 0.1
        yaw += cmd.angular * 0.1
        if prev == TURN_CORNER and cmd.state == FOLLOW_WALL:
            corners += 1
        prev = cmd.state
        clearance = min(clearance, *(distance_to_segment(x, y, s) for s in walls))
    assert corners >= 3
    assert clearance > ROBOT_RADIUS + 0.05
