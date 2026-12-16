"""Content of the std_msgs/String messages exchanged by the nodes (JSON, no custom types).

Plan reports go from the planner to the mission manager and the logger; events (mission,
safety, path follower) are small JSON objects with a "kind" and a simulation "time".
"""

from dataclasses import asdict, dataclass, field, fields
import json
from typing import Any, Dict, Optional, Tuple

from .frames import Point2D

PLAN_STATUS_PLANNED = 'planned'
PLAN_STATUS_FAILED = 'failed'
PLAN_STATUS_BLOCKED = 'path_blocked'
PLAN_STATUSES = (PLAN_STATUS_PLANNED, PLAN_STATUS_FAILED, PLAN_STATUS_BLOCKED)


@dataclass(frozen=True)
class PlanReport:
    """Result of one planning request (or a notice that the current path became blocked)."""

    request_id: int
    status: str
    is_replan: bool
    start: Optional[Point2D] = None
    goal: Optional[Point2D] = None
    failure_reason: str = ''
    expanded_cells: int = 0
    search_time_ms: float = 0.0
    planning_time_ms: float = 0.0
    path_length_m: float = 0.0
    straight_moves: int = 0
    diagonal_moves: int = 0
    turn_count: int = 0
    waypoint_count: int = 0
    # The checkpoint itself lies in the inflated obstacle zone and no free cell is close
    # enough to end the path at instead (a failure the mission may answer by skipping it).
    goal_blocked: bool = False
    # Distance from the checkpoint to the free cell the path ends at, when it was moved.
    goal_shift_m: float = 0.0
    # Where the published path ends (the goal itself unless it was moved).
    path_end: Optional[Point2D] = None

    def __post_init__(self) -> None:
        if self.status not in PLAN_STATUSES:
            raise ValueError(f'Unknown plan status: {self.status}')

    @property
    def success(self) -> bool:
        """True when a new path was published."""
        return self.status == PLAN_STATUS_PLANNED

    def to_json(self) -> str:
        """Serialise for std_msgs/String."""
        return json.dumps(asdict(self))

    @classmethod
    def from_json(cls, text: str) -> 'PlanReport':
        """Parse a report; unknown keys are ignored, points become tuples."""
        data = json.loads(text)
        known = {item.name for item in fields(cls)}
        values = {key: value for key, value in data.items() if key in known}
        for key in ('start', 'goal', 'path_end'):
            if values.get(key) is not None:
                values[key] = _point(values[key])
        return cls(**values)


@dataclass(frozen=True)
class Event:
    """Something that happened at a given simulation time."""

    kind: str
    time: float
    data: Dict[str, Any] = field(default_factory=dict)

    def to_json(self) -> str:
        """Serialise for std_msgs/String: {"kind", "time", **data}."""
        return json.dumps({'kind': self.kind, 'time': self.time, **self.data})

    @classmethod
    def from_json(cls, text: str) -> 'Event':
        """Parse an event; kind and time are mandatory."""
        data = json.loads(text)
        if not isinstance(data, dict) or 'kind' not in data or 'time' not in data:
            raise ValueError('An event needs "kind" and "time"')
        kind = str(data.pop('kind'))
        time = float(data.pop('time'))
        return cls(kind, time, data)


def _point(value: Any) -> Point2D:
    x, y = value
    return float(x), float(y)


def point_list(values: Any) -> Tuple[Point2D, ...]:
    """Convert a JSON list of [x, y] pairs to a tuple of points."""
    return tuple(_point(value) for value in values)
