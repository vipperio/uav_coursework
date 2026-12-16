"""Best-first grid search: f(n) = g(n) + w * h(n) (formula (7)).

A*, Weighted A* and Dijkstra are this one search with different heuristic and weight.
"""

import heapq
import itertools
import math
import time
from typing import Callable, Dict, Optional

from ..grid_map import Cell
from ..traversability import TraversabilityGrid
from .heuristics import Heuristic
from .neighborhoods import Neighborhood
from .planner_interface import PathPlanner, PlanResult

MILLISECONDS_PER_SECOND = 1000.0


class GraphSearchPlanner(PathPlanner):
    """Generic weighted best-first search on a grid; counts expanded cells and time."""

    name = 'graph_search'

    def __init__(self, neighborhood: Neighborhood, heuristic: Heuristic,
                 heuristic_weight: float,
                 clock: Callable[[], float] = time.perf_counter) -> None:
        if heuristic_weight < 0.0:
            raise ValueError('Heuristic weight must not be negative')
        self.neighborhood = neighborhood
        self.heuristic = heuristic
        self.heuristic_weight = heuristic_weight
        self._clock = clock

    def plan(self, grid: TraversabilityGrid, start: Cell, goal: Cell) -> PlanResult:
        """Search from start to goal; the result carries the cell path and statistics."""
        started_at = self._clock()
        for label, cell in (('Start', start), ('Goal', goal)):
            if not grid.contains(cell):
                return self._failure(started_at, 0, f'{label} cell {cell} is outside the map')
            if grid.is_blocked(cell):
                return self._failure(started_at, 0, f'{label} cell {cell} is blocked')

        tie_breaker = itertools.count()
        best_cost: Dict[Cell, float] = {start: 0.0}
        parent: Dict[Cell, Optional[Cell]] = {start: None}
        closed = set()
        open_heap = [(self._priority(0.0, start, goal), next(tie_breaker), start)]

        while open_heap:
            _, _, cell = heapq.heappop(open_heap)
            if cell in closed:
                continue
            closed.add(cell)
            if cell == goal:
                return PlanResult(True, self._reconstruct(parent, goal), len(closed),
                                  self._elapsed_ms(started_at), best_cost[goal])
            for neighbor, move_cost in self.neighborhood.neighbors(grid, cell):
                if neighbor in closed:
                    continue
                cost = best_cost[cell] + move_cost * grid.step_cost_factor(neighbor)
                if cost < best_cost.get(neighbor, math.inf):
                    best_cost[neighbor] = cost
                    parent[neighbor] = cell
                    heapq.heappush(open_heap, (self._priority(cost, neighbor, goal),
                                               next(tie_breaker), neighbor))
        return self._failure(started_at, len(closed), 'No path exists between start and goal')

    def _priority(self, cost: float, cell: Cell, goal: Cell) -> float:
        return cost + self.heuristic_weight * self.heuristic(cell, goal)

    @staticmethod
    def _reconstruct(parent: Dict[Cell, Optional[Cell]], goal: Cell):
        path = []
        cell: Optional[Cell] = goal
        while cell is not None:
            path.append(cell)
            cell = parent[cell]
        return tuple(reversed(path))

    def _elapsed_ms(self, started_at: float) -> float:
        return (self._clock() - started_at) * MILLISECONDS_PER_SECOND

    def _failure(self, started_at: float, expanded: int, reason: str) -> PlanResult:
        return PlanResult(False, (), expanded, self._elapsed_ms(started_at), math.inf, reason)
