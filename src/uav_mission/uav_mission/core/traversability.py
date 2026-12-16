"""Obstacle inflation by the safety margin and the cost grid used by the planners."""

import math
from typing import List, Optional, Tuple

import numpy as np

from .grid_map import Cell, GridMap

UNIT_COST_FACTOR = 1.0
GEOMETRY_EPSILON = 1e-9


def inflation_offsets(radius_m: float, resolution: float) -> List[Tuple[int, int]]:
    """Cell offsets whose centres lie within radius_m of the centre cell (a discrete disc)."""
    if radius_m < 0.0:
        raise ValueError('Inflation radius must not be negative')
    reach = int(math.floor(radius_m / resolution + GEOMETRY_EPSILON))
    return [(dr, dc)
            for dr in range(-reach, reach + 1)
            for dc in range(-reach, reach + 1)
            if math.hypot(dr, dc) * resolution <= radius_m + GEOMETRY_EPSILON]


def inflate_obstacles(occupied: np.ndarray, radius_m: float, resolution: float) -> np.ndarray:
    """Return a mask where every cell closer than radius_m to an occupied cell is occupied."""
    height, width = occupied.shape
    inflated = occupied.copy()
    for dr, dc in inflation_offsets(radius_m, resolution):
        source = occupied[max(0, -dr):height - max(0, dr), max(0, -dc):width - max(0, dc)]
        inflated[max(0, dr):height - max(0, -dr), max(0, dc):width - max(0, -dc)] |= source
    return inflated


class TraversabilityGrid:
    """Grid the planners search: blocked cells plus a step cost factor per cell.

    Blocked = occupied cells inflated by the safety margin (and unknown cells when they are
    not allowed). Unknown cells, when allowed, cost unknown_cost_factor times a free cell
    (methodology 8.1).
    """

    def __init__(self, geometry: GridMap, blocked: np.ndarray, unknown: np.ndarray,
                 unknown_cost_factor: float) -> None:
        if blocked.shape != (geometry.height, geometry.width) or blocked.shape != unknown.shape:
            raise ValueError('Masks must match the map size')
        if unknown_cost_factor < UNIT_COST_FACTOR:
            raise ValueError('Unknown cell cost factor must be >= 1 to keep A* admissible')
        self.geometry = geometry
        self._blocked = blocked
        self._unknown = unknown
        self.unknown_cost_factor = unknown_cost_factor

    @classmethod
    def from_map(cls, grid_map: GridMap, safety_margin: float, allow_unknown: bool,
                 unknown_cost_factor: float) -> 'TraversabilityGrid':
        """Inflate the map obstacles by safety_margin and build the planning grid."""
        blocked = inflate_obstacles(grid_map.occupied_mask(), safety_margin,
                                    grid_map.resolution)
        unknown = grid_map.unknown_mask() & ~blocked
        if not allow_unknown:
            blocked = blocked | unknown
        return cls(grid_map, blocked, unknown, unknown_cost_factor)

    @property
    def rows(self) -> int:
        """Number of grid rows."""
        return self.geometry.height

    @property
    def cols(self) -> int:
        """Number of grid columns."""
        return self.geometry.width

    @property
    def blocked_mask(self) -> np.ndarray:
        """Boolean array of cells the planner must not enter."""
        return self._blocked

    def contains(self, cell: Cell) -> bool:
        """True if the cell index lies inside the grid."""
        return self.geometry.contains(cell)

    def is_blocked(self, cell: Cell) -> bool:
        """Blocked or outside the grid."""
        return not self.contains(cell) or bool(self._blocked[cell])

    def step_cost_factor(self, cell: Cell) -> float:
        """Multiplier applied to the cost of entering the cell."""
        return self.unknown_cost_factor if self._unknown[cell] else UNIT_COST_FACTOR

    def find_nearest_free_cell(self, cell: Cell, max_radius_cells: int) -> Optional[Cell]:
        """Closest non-blocked cell within max_radius_cells (Chebyshev rings), or None."""
        best = None
        best_distance = math.inf
        for radius in range(max_radius_cells + 1):
            for dr in range(-radius, radius + 1):
                for dc in range(-radius, radius + 1):
                    if max(abs(dr), abs(dc)) != radius:
                        continue
                    candidate = (cell[0] + dr, cell[1] + dc)
                    candidate_distance = math.hypot(dr, dc)
                    if not self.is_blocked(candidate) and candidate_distance < best_distance:
                        best = candidate
                        best_distance = candidate_distance
            if best is not None:
                return best
        return None
