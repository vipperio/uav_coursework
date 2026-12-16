import math

import pytest

from uav_mission.core.follower_logic import (
    altitude_hold_speed, follower_mode, FollowerMode, GroundHeightTracker,
    PathTrackingController, to_command_frame)
from uav_mission.core.lidar_analysis import LidarScan
from uav_mission.core.mission_config import ObstacleDetectionSettings
from uav_mission.core.mission_state_machine import MissionState
from uav_mission.core.path_following import FollowerSettings

S = MissionState
FOLLOWING = FollowerSettings(0.6, 0.05, 0.8, 0.5)
DETECTION = ObstacleDetectionSettings(critical_distance=0.5, stop_distance_ahead=1.0,
                                      heading_sector_half_angle=0.35, goal_clearance=0.5)


def scan_with(ranges_by_angle, default=8.0):
    """8 beams, 45 degrees apart, starting at 0 rad (straight ahead of the sensor)."""
    ranges = [default] * 8
    for index, value in ranges_by_angle.items():
        ranges[index] = value
    return LidarScan(0.0, math.pi / 4, ranges, 0.1, 10.0)


@pytest.mark.parametrize('state, mode', [
    (S.FOLLOWING_PATH, FollowerMode.TRACK), (S.PLANNING, FollowerMode.HOLD),
    (S.HOLDING_AT_WAYPOINT, FollowerMode.HOLD), (S.WAITING_FOR_REPLAN, FollowerMode.HOLD),
    (S.TAKING_OFF, FollowerMode.SILENT), (S.LANDING, FollowerMode.SILENT),
    (S.FAILSAFE_LANDING, FollowerMode.SILENT), (S.COMPLETED, FollowerMode.SILENT),
    (None, FollowerMode.SILENT)])
def test_follower_mode(state, mode):
    assert follower_mode(state) is mode


def make_tracker(path=((0.0, 0.0), (5.0, 0.0))):
    tracker = PathTrackingController(FOLLOWING, DETECTION)
    tracker.set_path(path)
    return tracker


def test_free_way_gives_full_speed():
    step = make_tracker().step((0.0, 0.0), scan_with({}), sensor_yaw=0.0)
    assert not step.blocked
    assert (step.vx, step.vy) == pytest.approx((0.6, 0.0))
    assert step.obstacle_distance == 8.0 and step.remaining_distance == pytest.approx(5.0)


def test_obstacle_ahead_stops():
    step = make_tracker().step((0.0, 0.0), scan_with({0: 0.8}), sensor_yaw=0.0)
    assert step.blocked and (step.vx, step.vy) == (0.0, 0.0)
    assert step.obstacle_distance == 0.8


def test_sensor_yaw_rotates_the_checked_sector():
    # The drone flies +x; the sensor is turned by +90 deg, so +x is the beam at -90 deg.
    step = make_tracker().step((0.0, 0.0), scan_with({6: 0.8}), sensor_yaw=math.pi / 2)
    assert step.blocked
    assert not make_tracker().step((0.0, 0.0), scan_with({0: 0.8}),
                                   sensor_yaw=math.pi / 2).blocked


def test_obstacle_behind_the_goal_does_not_stop():
    tracker = make_tracker(((0.0, 0.0), (0.2, 0.0)))
    # 0.2 m left + 0.5 m clearance < 0.9 m: a wall 0.9 m away behind the checkpoint is fine.
    assert not tracker.step((0.0, 0.0), scan_with({0: 0.9}), 0.0).blocked
    assert tracker.step((0.0, 0.0), scan_with({0: 0.6}), 0.0).blocked


def test_missing_scan_blocks_and_finished_path_is_still():
    tracker = make_tracker()
    assert tracker.step((0.0, 0.0), None, 0.0).blocked
    done = tracker.step((5.0, 0.0), None, 0.0)
    assert not done.blocked and (done.vx, done.vy) == (0.0, 0.0)


def test_clear_drops_the_path():
    tracker = make_tracker()
    assert tracker.has_path
    tracker.clear()
    assert not tracker.has_path


def test_to_command_frame_rotates():
    assert to_command_frame((1.0, 0.0), math.pi / 2) == pytest.approx((0.0, 1.0))


@pytest.mark.parametrize('altitude, expected', [(2.0, 0.0), (1.0, 0.3), (1.8, 0.1),
                                                (5.0, -0.3)])
def test_altitude_hold_speed(altitude, expected):
    assert altitude_hold_speed(altitude, 2.0, 0.5, 0.3) == pytest.approx(expected)


def test_ground_height_is_frozen_when_takeoff_starts():
    tracker = GroundHeightTracker()
    tracker.update(S.WAITING_FOR_SYSTEM, None)
    assert tracker.ground_height is None
    tracker.update(S.PREARM_CHECK, 0.19)
    tracker.update(S.ARMING, 0.2)
    tracker.update(S.TAKING_OFF, 1.0)
    tracker.update(S.FOLLOWING_PATH, 2.2)
    assert tracker.ground_height == 0.2
    late = GroundHeightTracker()
    late.update(S.FOLLOWING_PATH, 2.2)  # started in flight: best available value
    assert late.ground_height == 2.2


NEAR_DETECTION = ObstacleDetectionSettings(
    critical_distance=0.5, stop_distance_ahead=1.0, heading_sector_half_angle=0.35,
    goal_clearance=0.5, near_stop_distance=0.7, near_sector_half_angle=1.2)


def test_obstacle_beside_the_path_inside_the_margin_stops():
    tracker = PathTrackingController(FOLLOWING, NEAR_DETECTION)
    tracker.set_path(((0.0, 0.0), (5.0, 0.0)))
    # 45 degrees to the left, 0.6 m: outside the narrow sector, inside the margin
    step = tracker.step((0.0, 0.0), scan_with({1: 0.6}), sensor_yaw=0.0)
    assert step.blocked and step.obstacle_distance == 0.6 and step.vx == 0.0
    # the same return 0.8 m away, or behind the drone (135 degrees), does not stop it
    assert not tracker.step((0.0, 0.0), scan_with({1: 0.8}), sensor_yaw=0.0).blocked
    assert not tracker.step((0.0, 0.0), scan_with({3: 0.3}), sensor_yaw=0.0).blocked


CORRIDOR_DETECTION = ObstacleDetectionSettings(
    critical_distance=0.5, stop_distance_ahead=1.15, heading_sector_half_angle=0.35,
    goal_clearance=0.5, path_corridor_half_width=0.7)


def test_obstacle_the_detour_goes_around_does_not_stop_the_drone():
    # The detour heads +x to a corner 0.3 m ahead (the carrot waits there), then turns to +y:
    # a return 1.1 m straight ahead is 0.8 m from the path (planning inflation) - not on the
    # way, although it is inside the heading sector and closer than the stop distance.
    cornering = FollowerSettings(0.6, 0.05, 0.8, 0.5, corner_angle_threshold=0.5,
                                 corner_switch_distance=0.1)
    detour = ((0.0, 0.0), (0.3, 0.0), (0.3, 3.0))
    tracker = PathTrackingController(cornering, CORRIDOR_DETECTION)
    tracker.set_path(detour)
    step = tracker.step((0.0, 0.0), scan_with({0: 1.1}), sensor_yaw=0.0)
    assert step.vy == pytest.approx(0.0) and step.vx > 0.0
    assert not step.blocked and step.obstacle_distance == 1.1
    # without the corridor (old rule) every return in the sector stops it
    old = PathTrackingController(cornering, ObstacleDetectionSettings(0.5, 1.15, 0.35, 0.5))
    old.set_path(detour)
    assert old.step((0.0, 0.0), scan_with({0: 1.1}), sensor_yaw=0.0).blocked


def test_obstacle_on_the_path_ahead_stops_with_the_corridor():
    tracker = PathTrackingController(FOLLOWING, CORRIDOR_DETECTION)
    tracker.set_path(((0.0, 0.0), (5.0, 0.0)))
    step = tracker.step((0.0, 0.0), scan_with({0: 1.1}), sensor_yaw=0.0)
    assert step.blocked and step.obstacle_distance == 1.1
    # farther than the stop distance, or outside the sector: the drone flies on
    assert not tracker.step((0.0, 0.0), scan_with({0: 1.2}), sensor_yaw=0.0).blocked
    assert not tracker.step((0.0, 0.0), scan_with({1: 0.9}), sensor_yaw=0.0).blocked


def test_corridor_with_a_zero_length_segment_and_a_path_shorter_than_the_stop_distance():
    tracker = PathTrackingController(FOLLOWING, CORRIDOR_DETECTION)
    tracker.set_path(((0.0, 0.0), (0.0, 0.0), (5.0, 0.0)))  # zero-length first segment
    assert tracker.step((0.0, 0.0), scan_with({0: 1.0}), sensor_yaw=0.0).blocked
    tracker.set_path(((0.0, 0.0), (0.6, 0.0)))  # the whole path is within the check range
    assert tracker.step((0.0, 0.0), scan_with({0: 0.9}), sensor_yaw=0.0).blocked
