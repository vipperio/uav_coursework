"""Carrot-following of a metric path with a distance-based speed profile (FR-7, 8.3).

Corner handling keeps the actual flight inside the planned corridor: a carrot never passes a
corner vertex (turn sharper than corner_angle_threshold) until the drone is within
corner_switch_distance of it, and the speed falls with the distance to that corner. So the
drone cuts a corner by at most corner_switch_distance instead of up to the lookahead.
"""

from dataclasses import dataclass
import math
from typing import List, Optional, Sequence, Tuple

from .frames import Point2D, distance, normalize_angle

ZERO_LENGTH = 1e-9


@dataclass(frozen=True)
class FollowerSettings:
    """Speed limits (m/s), approach gain (1/s), carrot distance (m) and corner handling.

    The corner defaults (threshold pi, switch distance 0) disable the corner handling.
    """

    max_speed: float
    min_speed: float
    approach_gain: float
    lookahead_distance: float
    corner_angle_threshold: float = math.pi
    corner_switch_distance: float = 0.0

    def __post_init__(self) -> None:
        if self.max_speed <= 0.0:
            raise ValueError('max_speed must be positive')
        if not 0.0 <= self.min_speed <= self.max_speed:
            raise ValueError('min_speed must be in [0, max_speed]')
        if self.approach_gain <= 0.0:
            raise ValueError('approach_gain must be positive')
        if self.lookahead_distance <= 0.0:
            raise ValueError('lookahead_distance must be positive')
        if not 0.0 < self.corner_angle_threshold <= math.pi:
            raise ValueError('corner_angle_threshold must be in (0, pi]')
        if self.corner_switch_distance < 0.0:
            raise ValueError('corner_switch_distance must not be negative')


@dataclass(frozen=True)
class VelocityCommand:
    """Horizontal velocity in the path frame plus diagnostics."""

    vx: float
    vy: float
    remaining_distance: float
    carrot: Point2D

    @property
    def speed(self) -> float:
        """Magnitude of the commanded velocity."""
        return math.hypot(self.vx, self.vy)


STOP = VelocityCommand(0.0, 0.0, 0.0, (0.0, 0.0))


class VelocityProfile:
    """speed = clamp(gain * remaining, min_speed, max_speed); never above max_speed."""

    def __init__(self, settings: FollowerSettings) -> None:
        self.settings = settings

    def speed_for(self, remaining_distance: float) -> float:
        """Commanded speed for the given remaining distance to the goal point."""
        if remaining_distance <= 0.0:
            return 0.0
        speed = self.settings.approach_gain * remaining_distance
        return min(self.settings.max_speed, max(self.settings.min_speed, speed))


def project_on_segment(point: Point2D, start: Point2D, end: Point2D) -> Tuple[float, Point2D]:
    """Return (fraction along segment in [0, 1], closest point on segment)."""
    seg_x = end[0] - start[0]
    seg_y = end[1] - start[1]
    length_sq = seg_x * seg_x + seg_y * seg_y
    if length_sq < ZERO_LENGTH:
        return 0.0, start
    fraction = ((point[0] - start[0]) * seg_x + (point[1] - start[1]) * seg_y) / length_sq
    fraction = min(1.0, max(0.0, fraction))
    return fraction, (start[0] + fraction * seg_x, start[1] + fraction * seg_y)


class PathFollower:
    """Follows a polyline: tracks progress monotonically and steers to a carrot ahead."""

    def __init__(self, settings: FollowerSettings) -> None:
        self.settings = settings
        self.profile = VelocityProfile(settings)
        self._points: List[Point2D] = []
        self._cumulative: List[float] = []
        self._corner_arc_lengths: List[float] = []
        self._segment_index = 0

    @property
    def has_path(self) -> bool:
        """True while a path with at least one point is loaded."""
        return bool(self._points)

    @property
    def path(self) -> List[Point2D]:
        """The loaded path (copy)."""
        return list(self._points)

    @property
    def current_segment_index(self) -> int:
        """Index of the segment the drone is currently on."""
        return self._segment_index

    def set_path(self, points: Sequence[Point2D]) -> None:
        """Load a new path and restart progress tracking."""
        if not points:
            raise ValueError('Path must contain at least one point')
        self._points = list(points)
        self._cumulative = [0.0]
        for a, b in zip(self._points, self._points[1:]):
            self._cumulative.append(self._cumulative[-1] + distance(a, b))
        self._corner_arc_lengths = [
            self._cumulative[index] for index in range(1, len(self._points) - 1)
            if turn_angle(self._points[index - 1], self._points[index],
                          self._points[index + 1]) > self.settings.corner_angle_threshold]
        self._segment_index = 0

    def clear(self) -> None:
        """Drop the current path (e.g. when it became invalid)."""
        self._points = []
        self._cumulative = []
        self._corner_arc_lengths = []
        self._segment_index = 0

    def compute_command(self, position: Point2D) -> VelocityCommand:
        """Velocity toward the carrot; speed shrinks with the remaining path length."""
        if not self._points:
            return STOP
        progress, closest = self._update_progress(position)
        total = self._cumulative[-1]
        remaining = (total - progress) + distance(position, closest)
        carrot_arc = min(total, progress + self.settings.lookahead_distance)
        speed = self.profile.speed_for(remaining)
        corner = self._next_corner(progress)
        if corner is not None:
            carrot_arc = min(carrot_arc, corner)
            speed = min(speed, self.profile.speed_for(corner - progress))
        carrot = self._point_at(carrot_arc)
        to_carrot = (carrot[0] - position[0], carrot[1] - position[1])
        carrot_distance = math.hypot(*to_carrot)
        if carrot_distance < ZERO_LENGTH:
            return VelocityCommand(0.0, 0.0, remaining, carrot)
        return VelocityCommand(speed * to_carrot[0] / carrot_distance,
                               speed * to_carrot[1] / carrot_distance, remaining, carrot)

    def _next_corner(self, progress: float) -> Optional[float]:
        """Arc length of the first corner not yet within corner_switch_distance."""
        for corner in self._corner_arc_lengths:
            if corner - progress > self.settings.corner_switch_distance:
                return corner
        return None

    def _update_progress(self, position: Point2D) -> Tuple[float, Point2D]:
        """Closest projection on segments from the current one onward (never goes back)."""
        if len(self._points) == 1:
            return 0.0, self._points[0]
        best: Optional[Tuple[float, int, float, Point2D]] = None
        for index in range(self._segment_index, len(self._points) - 1):
            fraction, closest = project_on_segment(
                position, self._points[index], self._points[index + 1])
            gap = distance(position, closest)
            if best is None or gap < best[0]:
                best = (gap, index, fraction, closest)
        _, index, fraction, closest = best
        self._segment_index = index
        segment_length = self._cumulative[index + 1] - self._cumulative[index]
        return self._cumulative[index] + fraction * segment_length, closest

    def _point_at(self, arc_length: float) -> Point2D:
        """Point on the path at the given arc length from its start."""
        for index in range(len(self._points) - 1):
            start_s = self._cumulative[index]
            end_s = self._cumulative[index + 1]
            if arc_length <= end_s and end_s - start_s > ZERO_LENGTH:
                fraction = (arc_length - start_s) / (end_s - start_s)
                a = self._points[index]
                b = self._points[index + 1]
                return a[0] + fraction * (b[0] - a[0]), a[1] + fraction * (b[1] - a[1])
        return self._points[-1]


def turn_angle(previous: Point2D, vertex: Point2D, following: Point2D) -> float:
    """Absolute heading change at vertex between the incoming and outgoing segments."""
    heading_in = math.atan2(vertex[1] - previous[1], vertex[0] - previous[0])
    heading_out = math.atan2(following[1] - vertex[1], following[0] - vertex[0])
    return abs(normalize_angle(heading_out - heading_in))
