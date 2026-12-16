"""LiDAR scan analysis: minimum distance and obstacle ahead (FR-10)."""

from dataclasses import dataclass
import math
from typing import Iterator, List, Optional, Sequence, Tuple

from .frames import Point2D, Transform2D, normalize_angle


@dataclass(frozen=True)
class LidarScan:
    """Planar scan in the sensor frame (same fields as sensor_msgs/LaserScan)."""

    angle_min: float
    angle_increment: float
    ranges: Sequence[float]
    range_min: float
    range_max: float

    @classmethod
    def from_laser_scan(cls, message) -> 'LidarScan':
        """Build from a sensor_msgs/LaserScan-like object (duck-typed)."""
        return cls(message.angle_min, message.angle_increment, tuple(message.ranges),
                   message.range_min, message.range_max)


def valid_returns(scan: LidarScan) -> Iterator[Tuple[float, float]]:
    """(angle, range) pairs with finite range inside [range_min, range_max]."""
    for index, value in enumerate(scan.ranges):
        if math.isfinite(value) and scan.range_min <= value <= scan.range_max:
            yield scan.angle_min + index * scan.angle_increment, value


def minimum_valid_distance(scan: LidarScan) -> Optional[float]:
    """Smallest valid range in the scan, or None when there are no valid returns."""
    return min((value for _, value in valid_returns(scan)), default=None)


def minimum_distance_in_sector(scan: LidarScan, center_angle: float,
                               half_width: float) -> Optional[float]:
    """Smallest valid range whose bearing is within half_width of center_angle."""
    return min((value for angle, value in valid_returns(scan)
                if abs(normalize_angle(angle - center_angle)) <= half_width), default=None)


def is_obstacle_ahead(scan: LidarScan, heading_in_sensor_frame: float, half_width: float,
                      stop_distance: float) -> bool:
    """True if something is closer than stop_distance in the direction of motion."""
    nearest = minimum_distance_in_sector(scan, heading_in_sensor_frame, half_width)
    return nearest is not None and nearest < stop_distance


def scan_points_in_frame(scan: LidarScan, sensor_pose: Transform2D,
                         max_range: float) -> List[Point2D]:
    """Valid returns closer than max_range as points of the frame where sensor_pose is given."""
    return [sensor_pose.apply((value * math.cos(angle), value * math.sin(angle)))
            for angle, value in valid_returns(scan) if value <= max_range]
