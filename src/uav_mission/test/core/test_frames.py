import math
from types import SimpleNamespace

import pytest

from uav_mission.core.frames import (
    Pose3D, Transform2D, body_vector_to_world, distance, normalize_angle,
    pose_from_pose_message, pose_from_transform_message, quaternion_from_yaw, rotate_vector,
    world_vector_to_body, yaw_from_quaternion)


@pytest.mark.parametrize('angle, expected', [
    (0.0, 0.0), (math.pi / 2, math.pi / 2), (3 * math.pi, -math.pi),
    (-3 * math.pi / 2, math.pi / 2), (2 * math.pi + 0.1, 0.1)])
def test_normalize_angle_wraps_into_half_open_interval(angle, expected):
    assert normalize_angle(angle) == pytest.approx(expected)


@pytest.mark.parametrize('yaw', [0.0, 0.5, -1.2, math.pi - 0.01, -math.pi + 0.01])
def test_quaternion_round_trip_preserves_yaw(yaw):
    assert yaw_from_quaternion(*quaternion_from_yaw(yaw)) == pytest.approx(yaw)


def test_identity_quaternion_has_zero_yaw():
    assert yaw_from_quaternion(0.0, 0.0, 0.0, 1.0) == 0.0


def test_rotate_vector_quarter_turn():
    assert rotate_vector((1.0, 0.0), math.pi / 2) == pytest.approx((0.0, 1.0))


def test_world_and_body_vectors_are_inverse():
    body = world_vector_to_body((1.0, 2.0), 0.7)
    assert body_vector_to_world(body, 0.7) == pytest.approx((1.0, 2.0))


def test_world_vector_to_body_for_drone_facing_north():
    # Velocity along world +y is "forward" (+x) for a drone yawed by +90 degrees.
    assert world_vector_to_body((0.0, 1.0), math.pi / 2) == pytest.approx((1.0, 0.0))


def test_transform_apply_inverse_and_compose():
    map_to_odom = Transform2D(8.4, 1.8, math.pi / 2)
    point = (1.0, 0.0)
    world = map_to_odom.apply(point)
    assert world == pytest.approx((8.4, 2.8))
    assert map_to_odom.inverse().apply(world) == pytest.approx(point)
    identity = map_to_odom.compose(map_to_odom.inverse())
    assert (identity.x, identity.y, identity.yaw) == pytest.approx((0.0, 0.0, 0.0))
    chained = Transform2D(1.0, 0.0, 0.0).compose(Transform2D(0.0, 2.0, math.pi))
    assert chained.apply((1.0, 0.0)) == pytest.approx((0.0, 2.0))


def test_default_transform_is_identity():
    assert Transform2D().apply((3.0, -4.0)) == (3.0, -4.0)


def test_distance():
    assert distance((0.0, 0.0), (3.0, 4.0)) == 5.0


def test_pose_from_transform_message():
    message = SimpleNamespace(
        translation=SimpleNamespace(x=1.0, y=2.0, z=3.0),
        rotation=SimpleNamespace(x=0.0, y=0.0, z=math.sin(0.25), w=math.cos(0.25)))
    pose = pose_from_transform_message(message)
    assert pose.position == (1.0, 2.0) and pose.z == 3.0
    assert pose.yaw == pytest.approx(0.5)
    assert pose.planar == Transform2D(1.0, 2.0, pose.yaw)


def test_pose_from_pose_message():
    message = SimpleNamespace(
        position=SimpleNamespace(x=1.0, y=2.0, z=3.0),
        orientation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0))
    assert pose_from_pose_message(message) == Pose3D(1.0, 2.0, 3.0, 0.0)
