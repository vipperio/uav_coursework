"""Neighbourhood models for grid search: 4- and 8-connected moves."""

from dataclasses import dataclass
import math
from typing import Dict, Iterator, Tuple

from ..grid_map import Cell
from ..traversability import TraversabilityGrid

STRAIGHT_MOVE_COST = 1.0
DIAGONAL_MOVE_COST = math.sqrt(2.0)


@dataclass(frozen=True)
class Neighborhood:
    """Allowed moves (d_row, d_col, cost). Diagonal moves never cut obstacle corners."""

    connectivity: int
    moves: Tuple[Tuple[int, int, float], ...]

    def neighbors(self, grid: TraversabilityGrid, cell: Cell) -> Iterator[Tuple[Cell, float]]:
        """Yield reachable neighbours of cell and the base cost of each move.

        A diagonal move is allowed only if both orthogonally adjacent cells are free, which
        forbids passing between two blocked cells and through an obstacle corner (8.2).
        """
        row, col = cell
        for d_row, d_col, cost in self.moves:
            target = (row + d_row, col + d_col)
            if grid.is_blocked(target):
                continue
            if d_row and d_col and (grid.is_blocked((row + d_row, col))
                                    or grid.is_blocked((row, col + d_col))):
                continue
            yield target, cost


FOUR_CONNECTED = Neighborhood(4, (
    (1, 0, STRAIGHT_MOVE_COST), (-1, 0, STRAIGHT_MOVE_COST),
    (0, 1, STRAIGHT_MOVE_COST), (0, -1, STRAIGHT_MOVE_COST)))

EIGHT_CONNECTED = Neighborhood(8, FOUR_CONNECTED.moves + (
    (1, 1, DIAGONAL_MOVE_COST), (1, -1, DIAGONAL_MOVE_COST),
    (-1, 1, DIAGONAL_MOVE_COST), (-1, -1, DIAGONAL_MOVE_COST)))

NEIGHBORHOODS: Dict[int, Neighborhood] = {4: FOUR_CONNECTED, 8: EIGHT_CONNECTED}


def get_neighborhood(connectivity: int) -> Neighborhood:
    """Return the neighbourhood model for 4 or 8 connectivity."""
    try:
        return NEIGHBORHOODS[connectivity]
    except KeyError:
        raise ValueError(f'Unsupported neighbourhood: {connectivity}') from None
