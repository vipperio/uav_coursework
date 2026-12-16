"""From an occupancy map, the drone pose and a goal to a published path (FR-5, FR-6, FR-9).

The planner node only converts messages; this module builds the planning grid (SLAM map,
optional overlay of fresh LiDAR returns, inflation), runs the configured planner, smooths the
result, and fills the plan report (table 7 metrics of one planning request).
"""

from dataclasses import dataclass
import math
import time
from typing import Callable, List, Optional, Sequence, Tuple

from .frames import Point2D
from .grid_map import Cell, GridMap
from .mission_config import MapSettings, SmoothingSettings
from .mission_messages import (
    PLAN_STATUS_BLOCKED, PLAN_STATUS_FAILED, PLAN_STATUS_PLANNED, PlanReport)
from .path_geometry import cells_to_world, count_move_types, count_turns, path_length
from .path_smoothing import smooth_path
from .path_validation import PathValidationResult, remaining_path, validate_path
from .planners.planner_factory import PlannerSettings, create_planner
from .traversability import TraversabilityGrid


@dataclass(frozen=True)
class PlanningSettings:
    """Everything that shapes a plan."""

    planner: PlannerSettings
    map: MapSettings
    smoothing: SmoothingSettings
    start_search_radius: float
    min_turn_angle: float
    # When the goal cell is in the inflated zone, the path may end at the nearest free cell
    # this close to it (0: never); kept below the acceptance tolerance by the configuration.
    goal_search_radius: float = 0.0


@dataclass(frozen=True)
class PlanOutcome:
    """The metric path (empty on failure) and the report sent with it."""

    path: Tuple[Point2D, ...]
    report: PlanReport


class PlanningPipeline:
    """Builds grids and plans; one instance per planner node."""

    def __init__(self, settings: PlanningSettings,
                 clock: Callable[[], float] = time.perf_counter) -> None:
        self.settings = settings
        self._clock = clock
        self._planner = create_planner(settings.planner, clock)
        self._planned_goal: Optional[Point2D] = None

    def overlay(self, grid_map: GridMap, obstacle_points: Sequence[Point2D]) -> GridMap:
        """SLAM map plus fresh LiDAR returns when the overlay is enabled."""
        if not self.settings.map.scan_overlay_enabled or not obstacle_points:
            return grid_map
        return grid_map.with_marked_obstacles(obstacle_points)

    def planning_grid(self, grid_map: GridMap) -> TraversabilityGrid:
        """Grid inflated by the safety margin plus the tracking error allowance."""
        return self._grid(grid_map, self.settings.map.planning_inflation)

    def validation_grid(self, grid_map: GridMap) -> TraversabilityGrid:
        """Grid inflated by the safety margin only: a path is abandoned only when it would
        really violate the margin, not because of the planning allowance."""
        return self._grid(grid_map, self.settings.map.safety_margin)

    def _grid(self, grid_map: GridMap, inflation: float) -> TraversabilityGrid:
        settings = self.settings.map
        return TraversabilityGrid.from_map(grid_map, inflation, settings.allow_unknown_cells,
                                           settings.unknown_cell_cost_factor)

    def plan(self, grid_map: GridMap, obstacle_points: Sequence[Point2D], start: Point2D,
             goal: Point2D, request_id: int) -> PlanOutcome:
        """Plan from the drone position to the goal; the path ends exactly at the goal.

        A request is a replan when a path to the same goal has already been published:
        the route of this leg is being replaced (table 7, number of replans).
        """
        started = self._clock()
        is_replan = goal == self._planned_goal
        grid = self.planning_grid(self.overlay(grid_map, obstacle_points))
        geometry = grid.geometry
        start_cell = geometry.world_to_cell(*start)
        goal_cell = geometry.world_to_cell(*goal)

        def failure(reason: str, expanded: int = 0, search_ms: float = 0.0,
                    goal_blocked: bool = False) -> PlanOutcome:
            report = PlanReport(request_id, PLAN_STATUS_FAILED, is_replan, start, goal,
                                failure_reason=reason, expanded_cells=expanded,
                                search_time_ms=search_ms,
                                planning_time_ms=self._elapsed_ms(started),
                                goal_blocked=goal_blocked)
            return PlanOutcome((), report)

        if not geometry.contains(goal_cell):
            return failure('goal is outside the map')
        goal_moved = False
        if grid.is_blocked(goal_cell):
            free_goal = self._free_cell_near_goal(grid, goal_cell, goal)
            if free_goal is None:
                return failure('goal is in the safety margin of an obstacle',
                               goal_blocked=True)
            goal_cell, goal_moved = free_goal, True
        search_start = start_cell
        if grid.is_blocked(start_cell):
            radius_cells = int(math.ceil(self.settings.start_search_radius /
                                         geometry.resolution))
            search_start = grid.find_nearest_free_cell(start_cell, radius_cells)
            if search_start is None:
                return failure('start is blocked and no free cell is near')
        result = self._planner.plan(grid, search_start, goal_cell)
        if not result.success:
            return failure(result.failure_reason or 'no path', result.expanded_cells,
                           result.planning_time_ms)
        smoothed = smooth_path(grid, result.cells, self.settings.smoothing.mode,
                               self.settings.smoothing.max_iterations)
        path = self._metric_path(geometry, smoothed, search_start != start_cell, start, goal,
                                 goal_moved)
        self._planned_goal = goal
        straight, diagonal = count_move_types(result.cells)
        report = PlanReport(
            request_id, PLAN_STATUS_PLANNED, is_replan, start, goal,
            expanded_cells=result.expanded_cells, search_time_ms=result.planning_time_ms,
            planning_time_ms=self._elapsed_ms(started), path_length_m=path_length(path),
            straight_moves=straight, diagonal_moves=diagonal,
            turn_count=count_turns(path, self.settings.min_turn_angle),
            waypoint_count=len(path),
            goal_shift_m=math.dist(path[-1], goal) if goal_moved else 0.0,
            path_end=path[-1])
        return PlanOutcome(tuple(path), report)

    def _free_cell_near_goal(self, grid: TraversabilityGrid, goal_cell: Cell,
                             goal: Point2D) -> Optional[Cell]:
        """Nearest free cell whose centre is within goal_search_radius of the goal, or None.

        The planning zone is the safety margin plus the tracking allowance; a checkpoint
        just inside that zone is still outside the safety margin, and the drone hovering at
        the free cell next to it keeps the full margin from the obstacle.
        """
        radius = self.settings.goal_search_radius
        if radius <= 0.0:
            return None
        geometry = grid.geometry
        cell = grid.find_nearest_free_cell(
            goal_cell, int(math.ceil(radius / geometry.resolution)))
        if cell is None or math.dist(geometry.cell_to_world(cell), goal) > radius:
            return None
        return cell

    @staticmethod
    def _metric_path(geometry: GridMap, cells, start_moved: bool, start: Point2D,
                     goal: Point2D, goal_moved: bool = False) -> List[Point2D]:
        """Cell centres with the exact start and goal at the ends.

        When the start cell was blocked the centre of the free cell the search started from
        stays in the path, so the drone first leaves the inflated zone. When the goal cell
        was blocked the path ends at the free cell found near it, outside the zone.
        """
        inner = cells_to_world(geometry, cells)[1:-1]
        if start_moved:
            inner = [geometry.cell_to_world(cells[0])] + inner
        end = geometry.cell_to_world(cells[-1]) if goal_moved else goal
        return [start] + inner + [end]

    def check_path(self, grid_map: GridMap, obstacle_points: Sequence[Point2D],
                   path: Sequence[Point2D], position: Point2D) -> PathValidationResult:
        """Is the part of the path still ahead free on the newest map and scan?"""
        grid = self.validation_grid(self.overlay(grid_map, obstacle_points))
        return validate_path(grid, remaining_path(path, position), skip_leading_blocked=True)

    def _elapsed_ms(self, started: float) -> float:
        return (self._clock() - started) * 1000.0


def blocked_path_report(request_id: int, position: Point2D, goal: Optional[Point2D],
                        result: PathValidationResult) -> PlanReport:
    """Notice that the current path crosses an obstacle (sent instead of a new path)."""
    reason = (f'segment {result.blocked_segment_index} crosses blocked cell '
              f'{result.blocked_cell}')
    return PlanReport(request_id, PLAN_STATUS_BLOCKED, False, position, goal,
                      failure_reason=reason)
