import math

import pytest

from uav_mission.core.path_following import (
    FollowerSettings, PathFollower, STOP, VelocityProfile, project_on_segment, turn_angle)

SETTINGS = FollowerSettings(max_speed=0.6, min_speed=0.05, approach_gain=0.8,
                            lookahead_distance=0.5)


@pytest.mark.parametrize('kwargs, message', [
    (dict(max_speed=0.0), 'max_speed'),
    (dict(min_speed=-0.1), 'min_speed'),
    (dict(min_speed=0.7), 'min_speed'),
    (dict(approach_gain=0.0), 'approach_gain'),
    (dict(lookahead_distance=0.0), 'lookahead'),
])
def test_invalid_settings(kwargs, message):
    arguments = dict(max_speed=0.6, min_speed=0.05, approach_gain=0.8, lookahead_distance=0.5)
    arguments.update(kwargs)
    with pytest.raises(ValueError, match=message):
        FollowerSettings(**arguments)


@pytest.mark.parametrize('remaining, expected', [
    (0.0, 0.0), (-1.0, 0.0), (0.01, 0.05), (0.5, 0.4), (10.0, 0.6)])
def test_velocity_profile_slows_down_near_goal_and_is_capped(remaining, expected):
    assert VelocityProfile(SETTINGS).speed_for(remaining) == pytest.approx(expected)


def test_project_on_segment():
    assert project_on_segment((1.0, 1.0), (0.0, 0.0), (2.0, 0.0)) == (0.5, (1.0, 0.0))
    assert project_on_segment((-1.0, 1.0), (0.0, 0.0), (2.0, 0.0)) == (0.0, (0.0, 0.0))
    assert project_on_segment((5.0, 1.0), (0.0, 0.0), (2.0, 0.0)) == (1.0, (2.0, 0.0))
    assert project_on_segment((5.0, 1.0), (1.0, 1.0), (1.0, 1.0)) == (0.0, (1.0, 1.0))


def test_no_path_means_stop():
    follower = PathFollower(SETTINGS)
    assert not follower.has_path
    assert follower.compute_command((0.0, 0.0)) is STOP
    assert STOP.speed == 0.0


def test_empty_path_is_rejected():
    with pytest.raises(ValueError):
        PathFollower(SETTINGS).set_path([])


def test_far_from_goal_moves_at_max_speed_toward_carrot():
    follower = PathFollower(SETTINGS)
    follower.set_path([(0.0, 0.0), (5.0, 0.0)])
    command = follower.compute_command((0.0, 0.0))
    assert command.speed == pytest.approx(0.6)
    assert command.vx == pytest.approx(0.6) and command.vy == pytest.approx(0.0)
    assert command.carrot == pytest.approx((0.5, 0.0))
    assert command.remaining_distance == pytest.approx(5.0)


def test_speed_never_exceeds_limit_anywhere_on_path():
    follower = PathFollower(SETTINGS)
    follower.set_path([(0.0, 0.0), (3.0, 0.0), (3.0, 3.0), (0.0, 3.0)])
    for x in [i * 0.25 for i in range(13)]:
        assert follower.compute_command((x, 0.1)).speed <= SETTINGS.max_speed + 1e-12


def test_cross_track_error_steers_back_to_path():
    follower = PathFollower(SETTINGS)
    follower.set_path([(0.0, 0.0), (5.0, 0.0)])
    command = follower.compute_command((1.0, 0.5))
    assert command.vy < 0.0 and command.vx > 0.0


def test_slows_down_when_approaching_end():
    follower = PathFollower(SETTINGS)
    follower.set_path([(0.0, 0.0), (2.0, 0.0)])
    near = follower.compute_command((1.9, 0.0))
    assert near.speed == pytest.approx(0.08)
    assert near.carrot == pytest.approx((2.0, 0.0))


def test_at_the_end_point_command_is_zero():
    follower = PathFollower(SETTINGS)
    follower.set_path([(0.0, 0.0), (2.0, 0.0)])
    command = follower.compute_command((2.0, 0.0))
    assert command.speed == 0.0 and command.remaining_distance == 0.0


def test_single_point_path_goes_straight_to_it():
    follower = PathFollower(SETTINGS)
    follower.set_path([(1.0, 1.0)])
    command = follower.compute_command((0.0, 1.0))
    assert command.vx > 0.0 and command.vy == pytest.approx(0.0)
    assert command.remaining_distance == pytest.approx(1.0)


def test_carrot_follows_corner_and_progress_is_monotonic():
    follower = PathFollower(SETTINGS)
    follower.set_path([(0.0, 0.0), (2.0, 0.0), (2.0, 2.0)])
    command = follower.compute_command((1.8, 0.0))
    assert command.carrot == pytest.approx((2.0, 0.3))
    assert follower.current_segment_index == 0
    follower.compute_command((2.0, 1.0))
    assert follower.current_segment_index == 1
    # Back near the first segment: progress does not jump backwards.
    follower.compute_command((1.0, 0.0))
    assert follower.current_segment_index == 1


def test_duplicate_points_are_tolerated():
    follower = PathFollower(SETTINGS)
    follower.set_path([(0.0, 0.0), (1.0, 0.0), (1.0, 0.0), (2.0, 0.0)])
    command = follower.compute_command((0.9, 0.0))
    assert command.carrot == pytest.approx((1.4, 0.0))
    assert math.isclose(command.remaining_distance, 1.1)


def test_path_copy_and_clear():
    follower = PathFollower(SETTINGS)
    follower.set_path([(0.0, 0.0), (1.0, 0.0)])
    copy = follower.path
    copy.append((9.0, 9.0))
    assert follower.path == [(0.0, 0.0), (1.0, 0.0)]
    follower.clear()
    assert not follower.has_path and follower.current_segment_index == 0


CORNER_SETTINGS = FollowerSettings(max_speed=0.6, min_speed=0.05, approach_gain=0.8,
                                   lookahead_distance=0.5, corner_angle_threshold=0.3,
                                   corner_switch_distance=0.1)


@pytest.mark.parametrize('kwargs', [
    dict(corner_angle_threshold=0.0), dict(corner_angle_threshold=4.0),
    dict(corner_switch_distance=-0.1)])
def test_invalid_corner_settings(kwargs):
    with pytest.raises(ValueError, match='corner'):
        FollowerSettings(max_speed=0.6, min_speed=0.05, approach_gain=0.8,
                         lookahead_distance=0.5, **kwargs)


def test_turn_angle():
    assert turn_angle((0.0, 0.0), (1.0, 0.0), (2.0, 0.0)) == pytest.approx(0.0)
    assert turn_angle((0.0, 0.0), (1.0, 0.0), (1.0, 1.0)) == pytest.approx(math.pi / 2)
    assert turn_angle((0.0, 0.0), (1.0, 0.0), (1.0, -1.0)) == pytest.approx(math.pi / 2)


def test_carrot_stops_at_corner_and_speed_falls_near_it():
    follower = PathFollower(CORNER_SETTINGS)
    follower.set_path([(0.0, 0.0), (2.0, 0.0), (2.0, 2.0)])
    command = follower.compute_command((1.8, 0.0))
    # Without corner handling the carrot would be 0.3 m up the second segment.
    assert command.carrot == pytest.approx((2.0, 0.0))
    assert command.vy == pytest.approx(0.0)
    assert command.speed == pytest.approx(0.8 * 0.2)
    assert command.remaining_distance == pytest.approx(2.2)


def test_carrot_passes_corner_inside_switch_distance():
    follower = PathFollower(CORNER_SETTINGS)
    follower.set_path([(0.0, 0.0), (2.0, 0.0), (2.0, 2.0)])
    command = follower.compute_command((1.95, 0.0))
    assert command.carrot[1] > 0.0
    assert command.vy > 0.0


def test_gentle_bend_is_not_a_corner():
    follower = PathFollower(CORNER_SETTINGS)
    follower.set_path([(0.0, 0.0), (2.0, 0.0), (4.0, 0.2)])
    command = follower.compute_command((1.8, 0.0))
    assert command.carrot[0] > 2.0
    assert command.speed == pytest.approx(0.6)


def test_cut_of_corner_is_bounded_by_switch_distance():
    follower = PathFollower(CORNER_SETTINGS)
    follower.set_path([(0.0, 0.0), (2.0, 0.0), (2.0, 2.0)])
    position = (0.0, 0.0)
    step = 0.025  # m per iteration along the commanded direction
    worst = 0.0
    for _ in range(400):
        command = follower.compute_command(position)
        if command.speed == 0.0:
            break
        position = (position[0] + step * command.vx / command.speed,
                    position[1] + step * command.vy / command.speed)
        worst = max(worst, distance_to_polyline(position))
    assert distance_to_polyline(position) < 0.1 and position[1] > 1.9
    assert worst <= CORNER_SETTINGS.corner_switch_distance + 1e-6


def distance_to_polyline(point):
    first = abs(point[1]) if point[0] <= 2.0 else math.hypot(point[0] - 2.0, point[1])
    second = abs(point[0] - 2.0) if point[1] >= 0.0 else math.hypot(point[0] - 2.0, point[1])
    return min(first, second)
