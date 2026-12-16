"""Planner registry and factory: the algorithm is chosen by configuration (NFR-8, NFR-9)."""

from dataclasses import dataclass
import time
from typing import Callable, Dict

from .graph_search_planner import GraphSearchPlanner
from .heuristics import get_heuristic, zero_heuristic
from .neighborhoods import get_neighborhood
from .planner_interface import PathPlanner

PlannerClock = Callable[[], float]


@dataclass(frozen=True)
class PlannerSettings:
    """Algorithm name and its parameters, as read from the configuration."""

    algorithm: str
    neighborhood: int
    heuristic: str
    heuristic_weight: float


class AStarPlanner(GraphSearchPlanner):
    """Classic A*: admissible heuristic with weight exactly 1."""

    name = 'astar'


class WeightedAStarPlanner(GraphSearchPlanner):
    """Weighted A*: heuristic multiplied by w > 1, fewer expansions, possibly longer path."""

    name = 'weighted_astar'


class DijkstraPlanner(GraphSearchPlanner):
    """Dijkstra: no heuristic, h(n) = 0."""

    name = 'dijkstra'


def _build_astar(settings: PlannerSettings, clock: PlannerClock) -> PathPlanner:
    if settings.heuristic_weight != 1.0:
        raise ValueError('A* requires heuristic_weight = 1.0; use weighted_astar otherwise')
    return AStarPlanner(get_neighborhood(settings.neighborhood),
                        get_heuristic(settings.heuristic), 1.0, clock)


def _build_weighted_astar(settings: PlannerSettings, clock: PlannerClock) -> PathPlanner:
    if settings.heuristic_weight <= 1.0:
        raise ValueError('Weighted A* requires heuristic_weight > 1.0')
    return WeightedAStarPlanner(get_neighborhood(settings.neighborhood),
                                get_heuristic(settings.heuristic),
                                settings.heuristic_weight, clock)


def _build_dijkstra(settings: PlannerSettings, clock: PlannerClock) -> PathPlanner:
    return DijkstraPlanner(get_neighborhood(settings.neighborhood), zero_heuristic, 0.0, clock)


PlannerBuilder = Callable[[PlannerSettings, PlannerClock], PathPlanner]

PLANNER_BUILDERS: Dict[str, PlannerBuilder] = {
    'astar': _build_astar,
    'weighted_astar': _build_weighted_astar,
    'dijkstra': _build_dijkstra,
}


def register_planner(name: str, builder: PlannerBuilder) -> None:
    """Add a new algorithm without touching existing code (NFR-9)."""
    if name in PLANNER_BUILDERS:
        raise ValueError(f'Planner {name} is already registered')
    PLANNER_BUILDERS[name] = builder


def create_planner(settings: PlannerSettings,
                   clock: PlannerClock = time.perf_counter) -> PathPlanner:
    """Instantiate the planner named in settings.algorithm."""
    try:
        builder = PLANNER_BUILDERS[settings.algorithm]
    except KeyError:
        raise ValueError(f'Unknown planning algorithm: {settings.algorithm}') from None
    return builder(settings, clock)
