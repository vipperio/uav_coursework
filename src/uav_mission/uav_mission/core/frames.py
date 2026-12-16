"""Planar coordinate frame transforms and angle helpers."""

from dataclasses import dataclass
import math
from typing import Tuple

Point2D = Tuple[float, float]


def normalize_angle(angle: float) -> float:
    """Wrap an angle to the interval [-pi, pi)."""
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    """Return the rotation about the Z axis encoded in a quaternion."""
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def quaternion_from_yaw(yaw: float) -> Tuple[float, float, float, float]:
    """Return an (x, y, z, w) quaternion for a pure rotation about Z."""
    half = 0.5 * yaw
    return 0.0, 0.0, math.sin(half), math.cos(half)


def rotate_vector(vector: Point2D, angle: float) -> Point2D:
    """Rotate a 2D vector counter-clockwise by angle."""
    cos_a = math.cos(angle)
    sin_a = math.sin(angle)
    return (cos_a * vector[0] - sin_a * vector[1], sin_a * vector[0] + cos_a * vector[1])


def world_vector_to_body(vector: Point2D, body_yaw: float) -> Point2D:
    """Express a vector given in the parent frame in the body frame with the given yaw."""
    return rotate_vector(vector, -body_yaw)


def body_vector_to_world(vector: Point2D, body_yaw: float) -> Point2D:
    """Express a vector given in the body frame in the parent frame."""
    return rotate_vector(vector, body_yaw)


@dataclass(frozen=True)
class Transform2D:
    """Pose of a child frame in a parent frame: p_parent = R(yaw) * p_child + t."""

    x: float = 0.0
    y: float = 0.0
    yaw: float = 0.0

    def apply(self, point: Point2D) -> Point2D:
        """Map a point from the child frame to the parent frame."""
        rotated = rotate_vector(point, self.yaw)
        return rotated[0] + self.x, rotated[1] + self.y

    def inverse(self) -> 'Transform2D':
        """Return the transform mapping parent-frame points to the child frame."""
        back = rotate_vector((-self.x, -self.y), -self.yaw)
        return Transform2D(back[0], back[1], normalize_angle(-self.yaw))

    def compose(self, child: 'Transform2D') -> 'Transform2D':
        """Return self * child (child expressed in self's child frame)."""
        origin = self.apply((child.x, child.y))
        return Transform2D(origin[0], origin[1], normalize_angle(self.yaw + child.yaw))


def distance(a: Point2D, b: Point2D) -> float:
    """Euclidean distance between two points."""
    return math.hypot(a[0] - b[0], a[1] - b[1])


@dataclass(frozen=True)
class Pose3D:
    """Position and heading of the drone in a frame (planar pose plus height)."""

    x: float
    y: float
    z: float
    yaw: float

    @property
    def position(self) -> Point2D:
        """Horizontal position."""
        return self.x, self.y

    @property
    def planar(self) -> Transform2D:
        """The planar part as a transform (child = body)."""
        return Transform2D(self.x, self.y, self.yaw)


def pose_from_transform_message(transform) -> Pose3D:
    """Pose from a geometry_msgs/Transform-like object (duck-typed, no ROS import)."""
    translation = transform.translation
    rotation = transform.rotation
    return Pose3D(translation.x, translation.y, translation.z,
                  yaw_from_quaternion(rotation.x, rotation.y, rotation.z, rotation.w))


def pose_from_pose_message(pose) -> Pose3D:
    """Pose from a geometry_msgs/Pose-like object (position, orientation)."""
    orientation = pose.orientation
    return Pose3D(pose.position.x, pose.position.y, pose.position.z,
                  yaw_from_quaternion(orientation.x, orientation.y, orientation.z,
                                      orientation.w))
