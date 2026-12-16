"""Decisions of the path follower node: when to fly, hold or stay silent, the obstacle stop
(FR-10) and the conversion of the velocity into the frame ArduPilot expects."""

from dataclasses import dataclass
from enum import Enum
import math
from typing import Optional

from .frames import distance, Point2D, normalize_angle, rotate_vector
from .lidar_analysis import LidarScan, minimum_distance_in_sector, valid_returns
from .mission_config import ObstacleDetectionSettings
from .mission_state_machine import MissionState
from .path_following import FollowerSettings, PathFollower, project_on_segment
from .path_validation import remaining_path

S = MissionState


class FollowerMode(Enum):
    """What the follower publishes in a mission state."""

    TRACK = 'track'    # follow the current path
    HOLD = 'hold'      # zero horizontal velocity, keep the altitude (8.3, 8.4)
    SILENT = 'silent'  # publish nothing: takeoff, landing and after the mission (NFR-4)


_TRACK_STATES = frozenset({S.FOLLOWING_PATH})
_HOLD_STATES = frozenset({S.PLANNING, S.HOLDING_AT_WAYPOINT, S.WAITING_FOR_REPLAN})


def follower_mode(state: Optional[MissionState]) -> FollowerMode:
    """Commands are sent only between takeoff and landing; ArduPilot's own takeoff and LAND
    must not be overridden by velocity commands."""
    if state in _TRACK_STATES:
        return FollowerMode.TRACK
    if state in _HOLD_STATES:
        return FollowerMode.HOLD
    return FollowerMode.SILENT


@dataclass(frozen=True)
class FollowerStep:
    """Velocity in the planning frame (m/s) and whether an obstacle stopped the drone."""

    vx: float
    vy: float
    blocked: bool
    obstacle_distance: Optional[float]
    remaining_distance: float


class PathTrackingController:
    """PathFollower plus the LiDAR check in the direction of motion."""

    def __init__(self, following: FollowerSettings,
                 detection: ObstacleDetectionSettings) -> None:
        self.follower = PathFollower(following)
        self.detection = detection

    def set_path(self, points) -> None:
        """Load a new path."""
        self.follower.set_path(points)

    def clear(self) -> None:
        """Forget the path."""
        self.follower.clear()

    @property
    def has_path(self) -> bool:
        """True while a path is loaded."""
        return self.follower.has_path

    def step(self, position: Point2D, scan: Optional[LidarScan],
             sensor_yaw: float) -> FollowerStep:
        """Command toward the carrot unless an obstacle is closer than the stop distance in
        the direction of motion, or closer than near_stop_distance in the wide sector around
        it (beside the path, inside the safety margin). Returns farther than the rest of the
        path plus goal_clearance are ignored by the first check, so a wall behind the
        checkpoint does not stop the drone. Without a scan the drone does not move."""
        command = self.follower.compute_command(position)
        if command.speed == 0.0:
            return FollowerStep(0.0, 0.0, False, None, command.remaining_distance)
        if scan is None:
            return FollowerStep(0.0, 0.0, True, None, command.remaining_distance)
        heading = math.atan2(command.vy, command.vx)
        nearest = minimum_distance_in_sector(scan, normalize_angle(heading - sensor_yaw),
                                             self.detection.heading_sector_half_angle)
        check_range = min(self.detection.stop_distance_ahead,
                          command.remaining_distance + self.detection.goal_clearance)
        threat = self._nearest_return_on_the_way(scan, position, heading, sensor_yaw,
                                                 check_range)
        if threat is not None:
            return FollowerStep(0.0, 0.0, True, threat, command.remaining_distance)
        detection = self.detection
        if detection.near_stop_distance > 0.0:
            near = minimum_distance_in_sector(scan, normalize_angle(heading - sensor_yaw),
                                              detection.near_sector_half_angle)
            if near is not None and near < detection.near_stop_distance:
                return FollowerStep(0.0, 0.0, True, near, command.remaining_distance)
        return FollowerStep(command.vx, command.vy, False, nearest, command.remaining_distance)

    def _nearest_return_on_the_way(self, scan: LidarScan, position: Point2D, heading: float,
                                   sensor_yaw: float, check_range: float) -> Optional[float]:
        """Nearest return in the heading sector closer than check_range that blocks the way:
        within path_corridor_half_width of the next check_range metres of the path (any
        return in the sector when the corridor is 0). A detour planned around an obstacle
        keeps the planning inflation from it, so the obstacle is outside the corridor even
        while the detour still points at it."""
        detection = self.detection
        corridor = detection.path_corridor_half_width
        ahead = (_path_prefix(remaining_path(self.follower.path, position), check_range)
                 if corridor > 0.0 else [])
        sector_centre = normalize_angle(heading - sensor_yaw)
        nearest = None
        for angle, value in valid_returns(scan):
            if value >= check_range or (nearest is not None and value >= nearest):
                continue
            if abs(normalize_angle(angle - sector_centre)) > detection.heading_sector_half_angle:
                continue
            if corridor > 0.0:
                bearing = angle + sensor_yaw
                point = (position[0] + value * math.cos(bearing),
                         position[1] + value * math.sin(bearing))
                if _distance_to_polyline(point, ahead) >= corridor:
                    continue
            nearest = value
        return nearest


def _path_prefix(points, length: float):
    """The first `length` metres of a polyline."""
    prefix = [points[0]]
    for start, end in zip(points, points[1:]):
        step = distance(start, end)
        if step >= length:
            fraction = length / step if step > 0.0 else 0.0
            prefix.append((start[0] + fraction * (end[0] - start[0]),
                           start[1] + fraction * (end[1] - start[1])))
            return prefix
        prefix.append(end)
        length -= step
    return prefix


def _distance_to_polyline(point: Point2D, points) -> float:
    """Distance to the nearest segment (remaining_path gives at least two points)."""
    return min(distance(point, project_on_segment(point, start, end)[1])
               for start, end in zip(points, points[1:]))


_GROUND_STATES = frozenset({S.WAITING_FOR_SYSTEM, S.PREARM_CHECK, S.SETTING_GUIDED, S.ARMING})


class GroundHeightTracker:
    """Height of the drone standing on the ground: followed until the takeoff starts, then
    frozen. The altitude hold keeps ground height + takeoff altitude (ArduPilot's takeoff
    altitude is relative to the ground too)."""

    def __init__(self) -> None:
        self.ground_height: Optional[float] = None

    def update(self, state: Optional[MissionState], height: Optional[float]) -> None:
        """Feed the current state and height."""
        if height is not None and (state in _GROUND_STATES or self.ground_height is None):
            self.ground_height = height


def to_command_frame(velocity: Point2D, planning_to_command_yaw: float) -> Point2D:
    """Rotate a horizontal velocity from the planning frame into the command frame
    (yaw of the planning frame expressed in the command frame)."""
    return rotate_vector(velocity, planning_to_command_yaw)


def altitude_hold_speed(altitude: float, target: float, gain: float,
                        max_speed: float) -> float:
    """Vertical speed that keeps the flight altitude: gain * error, limited to max_speed."""
    return max(-max_speed, min(max_speed, gain * (target - altitude)))
