"""Common planner interface (NFR-8): every algorithm returns the same PlanResult."""

from abc import ABC, abstractmethod
from dataclasses import dataclass
from typing import Tuple

from ..grid_map import Cell
from ..traversability import TraversabilityGrid


@dataclass(frozen=True)
class PlanResult:
    """Outcome of one planning request."""

    success: bool
    cells: Tuple[Cell, ...]
    expanded_cells: int
    planning_time_ms: float
    path_cost: float
    failure_reason: str = ''


class PathPlanner(ABC):
    """Plans a cell path on a TraversabilityGrid."""

    name = 'abstract'

    @abstractmethod
    def plan(self, grid: TraversabilityGrid, start: Cell, goal: Cell) -> PlanResult:
        """Return a path from start to goal (inclusive) or a failed result."""
