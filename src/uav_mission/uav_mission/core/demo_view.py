"""What the demo visualizer shows in RViz (video of the defense; not used by the mission).

The layers are built from the same data and the same code as the mission itself: the margin
zone is the grid the planner validates paths against (SLAM map plus fresh LiDAR returns,
inflated by the safety margin), the paths are the ones the planner published, the targets and
the obstacle come from the mission and scenario events.
"""

import math
from typing import List, Optional, Sequence, Tuple

import numpy as np

from .frames import Point2D
from .grid_map import GridMap
from .mission_messages import Event, point_list
from .planning_pipeline import PlanningPipeline

# Cell values of the margin layer (nav_msgs/OccupancyGrid, drawn with the costmap palette in
# which 0 is transparent).
MARGIN_VALUE = 70
FREE_VALUE = 0
# A new path whose end is this close to the end of the previous one goes to the same
# checkpoint: it replaces the route of the leg (a replan, as in PlanningPipeline.plan).
SAME_GOAL_DISTANCE_M = 0.15


def margin_layer(pipeline: PlanningPipeline, grid_map: GridMap,
                 obstacle_points: Sequence[Point2D]) -> np.ndarray:
    """Row-major int8 values: MARGIN_VALUE where the drone would be closer than the safety
    margin to an obstacle (obstacles included), FREE_VALUE elsewhere."""
    grid = pipeline.validation_grid(pipeline.overlay(grid_map, obstacle_points))
    values = np.where(grid.blocked_mask, MARGIN_VALUE, FREE_VALUE).astype(np.int8)
    return values.reshape(-1)


class PathHistory:
    """Published paths in order, each marked as the first path of a leg or a replan."""

    def __init__(self) -> None:
        self.paths: List[Tuple[Tuple[Point2D, ...], bool]] = []

    def add(self, points: Sequence[Point2D]) -> Optional[bool]:
        """Store a path; True for a replan, False for the first path of a leg, None for an
        empty path (ignored)."""
        path = tuple(points)
        if not path:
            return None
        is_replan = bool(self.paths) and math.dist(self.paths[-1][0][-1],
                                                   path[-1]) <= SAME_GOAL_DISTANCE_M
        self.paths.append((path, is_replan))
        return is_replan

    def clear(self) -> None:
        """Forget all paths (a new mission started)."""
        self.paths.clear()


class Trajectory:
    """Positions of the drone, a new point only after min_step metres of travel."""

    def __init__(self, min_step: float) -> None:
        self.min_step = min_step
        self.points: List[Point2D] = []

    def add(self, point: Point2D) -> bool:
        """Append the point if the drone has moved far enough; True when appended."""
        if self.points and math.dist(self.points[-1], point) < self.min_step:
            return False
        self.points.append(point)
        return True

    def clear(self) -> None:
        """Forget the track (a new mission started)."""
        self.points.clear()


def mission_targets(event: Event) -> Optional[Tuple[Point2D, ...]]:
    """Checkpoints in the planning frame from a mission_started event, else None."""
    if event.kind != 'mission_started' or 'targets' not in event.data:
        return None
    return point_list(event.data['targets'])


def obstacle_footprint(event: Event) -> Optional[Tuple[str, Point2D, Point2D]]:
    """(name, lower-left, upper-right corner) in the planning frame from an
    obstacle_requested event, else None."""
    if event.kind != 'obstacle_requested' or event.data.get('footprint_map') is None:
        return None
    corner_a, corner_b = point_list(event.data['footprint_map'])
    return str(event.data.get('name', 'obstacle')), corner_a, corner_b
