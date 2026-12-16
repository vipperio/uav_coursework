"""Route of checkpoints: offsets -> absolute targets (formulas (3), (4)), arrival checks."""

from dataclasses import dataclass
from typing import List, Optional, Sequence

from .frames import Point2D, distance

MIN_ROUTE_POINTS = 4  # FR-4


@dataclass(frozen=True)
class RouteOffset:
    """Checkpoint given relative to the start pose (dx; dy), metres."""

    dx: float
    dy: float


class MissionRoute:
    """Ordered checkpoints M = [P1..Pn] relative to the start pose (formulas (1), (2))."""

    def __init__(self, offsets: Sequence[RouteOffset]) -> None:
        if len(offsets) < MIN_ROUTE_POINTS:
            raise ValueError(f'Route needs at least {MIN_ROUTE_POINTS} checkpoints')
        self.offsets = tuple(offsets)

    @classmethod
    def from_offset_lists(cls, offsets_x: Sequence[float],
                          offsets_y: Sequence[float]) -> 'MissionRoute':
        """Build from two parallel lists, the format used in the ROS parameter file."""
        if len(offsets_x) != len(offsets_y):
            raise ValueError('offsets_x and offsets_y must have the same length')
        return cls([RouteOffset(float(dx), float(dy)) for dx, dy in zip(offsets_x, offsets_y)])

    def targets_from_start(self, start: Point2D) -> List[Point2D]:
        """x_target = x0 - dx, y_target = y0 - dy (formulas (3), (4))."""
        return [(start[0] - offset.dx, start[1] - offset.dy) for offset in self.offsets]


def waypoint_error(actual: Point2D, target: Point2D) -> float:
    """Formula (8): Euclidean distance between actual and target positions."""
    return distance(actual, target)


class WaypointArrivalMonitor:
    """Reports arrival once the drone has stayed within tolerance for settle_time (FR-8)."""

    def __init__(self, tolerance: float, settle_time: float) -> None:
        if tolerance <= 0.0:
            raise ValueError('Tolerance must be positive')
        if settle_time < 0.0:
            raise ValueError('Settle time must not be negative')
        self.tolerance = tolerance
        self.settle_time = settle_time
        self._inside_since: Optional[float] = None

    def reset(self) -> None:
        """Forget the time the drone entered the tolerance zone."""
        self._inside_since = None

    def is_inside(self, position: Point2D, target: Point2D) -> bool:
        """True if the current error is within tolerance."""
        return waypoint_error(position, target) <= self.tolerance

    def update(self, position: Point2D, target: Point2D, now: float) -> bool:
        """Feed a new position; True once the arrival condition holds."""
        if not self.is_inside(position, target):
            self._inside_since = None
            return False
        if self._inside_since is None:
            self._inside_since = now
        return now - self._inside_since >= self.settle_time


class WaypointSequencer:
    """Keeps the index of the current checkpoint and switches to the next one."""

    def __init__(self, targets: Sequence[Point2D]) -> None:
        if not targets:
            raise ValueError('At least one target is required')
        self.targets = list(targets)
        self.index = 0

    @property
    def is_finished(self) -> bool:
        """True after the last checkpoint has been reached."""
        return self.index >= len(self.targets)

    @property
    def current_target(self) -> Optional[Point2D]:
        """Current checkpoint, or None when the route is finished."""
        return None if self.is_finished else self.targets[self.index]

    def advance(self) -> None:
        """Mark the current checkpoint reached and move to the next."""
        if self.is_finished:
            raise RuntimeError('Route is already finished')
        self.index += 1
