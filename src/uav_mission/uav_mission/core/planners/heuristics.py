"""Distance heuristics in cell units for grid search."""

import math
from typing import Callable, Dict

from ..grid_map import Cell
from .neighborhoods import DIAGONAL_MOVE_COST, STRAIGHT_MOVE_COST

Heuristic = Callable[[Cell, Cell], float]


def manhattan_distance(a: Cell, b: Cell) -> float:
    """|dr| + |dc|; exact cost on an obstacle-free 4-connected grid."""
    return float(abs(a[0] - b[0]) + abs(a[1] - b[1]))


def diagonal_distance(a: Cell, b: Cell) -> float:
    """Octile distance; exact cost on an obstacle-free 8-connected grid with diagonal sqrt(2)."""
    d_row = abs(a[0] - b[0])
    d_col = abs(a[1] - b[1])
    return (STRAIGHT_MOVE_COST * (d_row + d_col)
            + (DIAGONAL_MOVE_COST - 2.0 * STRAIGHT_MOVE_COST) * min(d_row, d_col))


def euclidean_distance(a: Cell, b: Cell) -> float:
    """Straight-line distance between cell indices."""
    return math.hypot(a[0] - b[0], a[1] - b[1])


def zero_heuristic(a: Cell, b: Cell) -> float:
    """h(n) = 0, which turns A* into Dijkstra."""
    return 0.0


HEURISTICS: Dict[str, Heuristic] = {
    'manhattan': manhattan_distance,
    'diagonal': diagonal_distance,
    'euclidean': euclidean_distance,
    'none': zero_heuristic,
}


def get_heuristic(name: str) -> Heuristic:
    """Return the heuristic registered under name."""
    try:
        return HEURISTICS[name]
    except KeyError:
        raise ValueError(f'Unknown heuristic: {name}') from None
