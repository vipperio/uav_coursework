"""Re-check a stored metric path against a freshly updated map (FR-9)."""

from dataclasses import dataclass
from typing import List, Optional, Sequence

from .frames import Point2D, distance
from .grid_map import Cell
from .path_following import project_on_segment
from .path_geometry import cells_on_segment
from .traversability import TraversabilityGrid


@dataclass(frozen=True)
class PathValidationResult:
    """is_valid, and for an invalid path the first blocked segment and cell."""

    is_valid: bool
    blocked_segment_index: Optional[int] = None
    blocked_cell: Optional[Cell] = None


def validate_path(grid: TraversabilityGrid, points: Sequence[Point2D],
                  first_segment: int = 0,
                  skip_leading_blocked: bool = False) -> PathValidationResult:
    """Check segments first_segment.. of a metric polyline on the (new) planning grid.

    Points are converted with the grid's own geometry, so the check works even after the
    SLAM map has grown and its origin moved. Leaving the map counts as blocked.
    With skip_leading_blocked, blocked cells at the very start of the path are ignored until
    the first free cell: the drone may already be inside an inflated zone and leaving it is
    allowed.
    """
    geometry = grid.geometry
    leading = skip_leading_blocked
    for index in range(first_segment, len(points) - 1):
        start = geometry.world_to_cell(*points[index])
        end = geometry.world_to_cell(*points[index + 1])
        for cell in cells_on_segment(start, end):
            blocked = grid.is_blocked(cell)
            if leading and blocked:
                continue
            leading = False
            if blocked:
                return PathValidationResult(False, index, cell)
    return PathValidationResult(True)


def remaining_path(points: Sequence[Point2D], position: Point2D) -> List[Point2D]:
    """The part of a polyline still ahead of the drone: its position, then the vertices after
    the segment closest to it."""
    if len(points) < 2:
        return [position] + list(points)
    gaps = [distance(position, project_on_segment(position, a, b)[1])
            for a, b in zip(points, points[1:])]
    closest = gaps.index(min(gaps))
    return [position] + list(points[closest + 1:])
