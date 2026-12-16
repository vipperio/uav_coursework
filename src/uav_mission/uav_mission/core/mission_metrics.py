"""Collection of the evaluation metrics of table 7."""

from dataclasses import asdict, dataclass, field
import math
from typing import Dict, List, Optional

from .frames import Point2D, distance
from .mission_messages import PlanReport


@dataclass
class WaypointRecord:
    """Error (formula (8)) recorded when a checkpoint is reached."""

    index: int
    target: Point2D
    actual: Point2D
    error: float


@dataclass
class MissionMetricsReport:
    """All table 7 metrics for one run."""

    planned_path_length_m: float
    travelled_distance_m: float
    planning_time_total_ms: float
    planning_time_max_ms: float
    expanded_cells_total: int
    plan_count: int
    replan_count: int
    straight_moves: int
    diagonal_moves: int
    turn_count: int
    mission_duration_s: Optional[float]
    min_obstacle_distance_m: Optional[float]
    max_waypoint_error_m: Optional[float]
    mean_waypoint_error_m: Optional[float]
    waypoints_reached: int
    success: bool
    waypoint_errors: List[WaypointRecord] = field(default_factory=list)
    plans: List[Dict] = field(default_factory=list)
    # Checkpoints (1-based) skipped because an obstacle made them unsafe to reach.
    skipped_waypoints: List[int] = field(default_factory=list)

    def to_dict(self) -> Dict:
        """Plain dict for YAML/JSON/CSV export."""
        return asdict(self)


class MissionMetricsRecorder:
    """Accumulates metrics during a mission.

    Planned length, move counts and turns are taken from the initial plan of each leg
    (the route the planner produced before any obstacle appeared); successful replans are
    counted as route replacements and every planning call adds its time and expansions to
    the totals. Odometry steps shorter than min_travel_step are accumulated until they add up,
    so hover jitter does not count as travelled distance.
    """

    def __init__(self, min_travel_step: float = 0.0) -> None:
        self.min_travel_step = min_travel_step
        self._planned_length = 0.0
        self._planning_times: List[float] = []
        self._expanded = 0
        self._replans = 0
        self._straight = 0
        self._diagonal = 0
        self._turns = 0
        self._travelled = 0.0
        self._last_position: Optional[Point2D] = None
        self._min_distance: Optional[float] = None
        self._waypoints: List[WaypointRecord] = []
        self._skipped: List[int] = []
        self._start_time: Optional[float] = None
        self._end_time: Optional[float] = None
        self._success = False
        self._plans: List[Dict] = []

    def record_plan(self, report: PlanReport) -> None:
        """Account for one planner call (blocked-path notices are not planner calls)."""
        if not report.success and report.status != 'failed':
            return
        self._planning_times.append(report.planning_time_ms)
        self._expanded += report.expanded_cells
        self._plans.append({'request_id': report.request_id, 'is_replan': report.is_replan,
                            'success': report.success,
                            'planning_time_ms': report.planning_time_ms,
                            'search_time_ms': report.search_time_ms,
                            'expanded_cells': report.expanded_cells,
                            'path_length_m': report.path_length_m})
        if not report.success:
            return
        if report.is_replan:
            self._replans += 1
            return
        self._straight += report.straight_moves
        self._diagonal += report.diagonal_moves
        self._turns += report.turn_count
        self._planned_length += report.path_length_m

    def record_position(self, position: Point2D) -> None:
        """Add the displacement since the last counted odometry sample."""
        if self._last_position is None:
            self._last_position = position
            return
        step = distance(self._last_position, position)
        if step >= self.min_travel_step:
            self._travelled += step
            self._last_position = position

    def record_obstacle_distance(self, value: Optional[float]) -> None:
        """Track the smallest valid LiDAR range seen in flight."""
        if value is None or not math.isfinite(value):
            return
        if self._min_distance is None or value < self._min_distance:
            self._min_distance = value

    def record_waypoint(self, index: int, target: Point2D, actual: Point2D) -> WaypointRecord:
        """Store the error of a reached checkpoint."""
        record = WaypointRecord(index, target, actual, distance(target, actual))
        self._waypoints.append(record)
        return record

    def record_skipped_waypoint(self, index: int) -> None:
        """A checkpoint the mission gave up because it lay in an obstacle's safety zone."""
        self._skipped.append(index)

    def mark_mission_start(self, now: float) -> None:
        """Takeoff started."""
        self._start_time = now

    def mark_mission_end(self, now: float, success: bool) -> None:
        """Landing finished (or mission aborted)."""
        self._end_time = now
        self._success = success

    def report(self) -> MissionMetricsReport:
        """Snapshot of all metrics."""
        errors = [record.error for record in self._waypoints]
        duration = None
        if self._start_time is not None and self._end_time is not None:
            duration = self._end_time - self._start_time
        return MissionMetricsReport(
            planned_path_length_m=self._planned_length,
            travelled_distance_m=self._travelled,
            planning_time_total_ms=sum(self._planning_times),
            planning_time_max_ms=max(self._planning_times, default=0.0),
            expanded_cells_total=self._expanded,
            plan_count=len(self._planning_times),
            replan_count=self._replans,
            straight_moves=self._straight,
            diagonal_moves=self._diagonal,
            turn_count=self._turns,
            mission_duration_s=duration,
            min_obstacle_distance_m=self._min_distance,
            max_waypoint_error_m=max(errors, default=None),
            mean_waypoint_error_m=sum(errors) / len(errors) if errors else None,
            waypoints_reached=len(errors),
            success=self._success,
            waypoint_errors=list(self._waypoints),
            plans=list(self._plans),
            skipped_waypoints=list(self._skipped),
        )
