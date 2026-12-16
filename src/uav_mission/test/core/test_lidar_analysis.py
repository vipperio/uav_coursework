import math
from types import SimpleNamespace

import pytest

from uav_mission.core.frames import Transform2D
from uav_mission.core.lidar_analysis import (
    LidarScan, is_obstacle_ahead, minimum_distance_in_sector, minimum_valid_distance,
    scan_points_in_frame, valid_returns)

INF = float('inf')
NAN = float('nan')


def make_scan(ranges):
    # Four beams: 0 (front), pi/2 (left), pi (back), 3pi/2 (right).
    return LidarScan(angle_min=0.0, angle_increment=math.pi / 2, ranges=ranges,
                     range_min=0.1, range_max=10.0)


def test_invalid_returns_are_ignored():
    scan = make_scan([0.05, INF, NAN, 12.0])
    assert list(valid_returns(scan)) == []
    assert minimum_valid_distance(scan) is None


def test_minimum_valid_distance():
    assert minimum_valid_distance(make_scan([3.0, 0.1, NAN, 10.0])) == 0.1


def test_sector_minimum_wraps_around_pi():
    scan = make_scan([5.0, 4.0, 1.0, 2.0])
    assert minimum_distance_in_sector(scan, 0.0, 0.1) == 5.0
    assert minimum_distance_in_sector(scan, -math.pi, 0.1) == 1.0
    assert minimum_distance_in_sector(scan, -math.pi / 2, 0.1) == 2.0
    assert minimum_distance_in_sector(scan, 0.7, 0.1) is None


def test_obstacle_ahead():
    scan = make_scan([0.8, 0.3, INF, INF])
    assert is_obstacle_ahead(scan, 0.0, 0.2, stop_distance=1.0)
    assert not is_obstacle_ahead(scan, 0.0, 0.2, stop_distance=0.5)
    assert not is_obstacle_ahead(scan, math.pi, 0.2, stop_distance=5.0)


def test_from_laser_scan_message():
    message = SimpleNamespace(angle_min=-1.0, angle_increment=0.5, ranges=[1.0, 2.0],
                              range_min=0.2, range_max=30.0)
    scan = LidarScan.from_laser_scan(message)
    assert scan.ranges == (1.0, 2.0) and scan.angle_min == -1.0 and scan.range_max == 30.0


def test_scan_points_in_frame_transforms_and_limits_range():
    scan = LidarScan(angle_min=0.0, angle_increment=math.pi / 2,
                     ranges=[1.0, 2.0, 5.0, float('inf')], range_min=0.1, range_max=10.0)
    points = scan_points_in_frame(scan, Transform2D(1.0, 1.0, math.pi / 2), max_range=3.0)
    assert len(points) == 2
    assert points[0] == pytest.approx((1.0, 2.0))
    assert points[1] == pytest.approx((-1.0, 1.0))
