"""Geometry of cell and metric paths: supercover lines, lengths, move and turn counts."""

import math
from typing import List, Sequence, Tuple

from .frames import Point2D, distance, normalize_angle
from .grid_map import Cell, GridMap


def _sign(value: int) -> int:
    return (value > 0) - (value < 0)


def cells_on_segment(start: Cell, end: Cell) -> List[Cell]:
    """All cells touched by the segment between two cell centres (supercover line).

    When the segment passes exactly through a cell corner both side cells are included,
    so a line-of-sight check can never slip between two blocked cells.
    """
    n_rows = abs(end[0] - start[0])
    n_cols = abs(end[1] - start[1])
    step_row = _sign(end[0] - start[0])
    step_col = _sign(end[1] - start[1])
    row, col = start
    cells = [start]
    i_row = i_col = 0
    while i_row < n_rows or i_col < n_cols:
        # Compare the parameter t at which the next row / column boundary is crossed.
        decision = (1 + 2 * i_row) * n_cols - (1 + 2 * i_col) * n_rows
        if decision == 0:
            cells.append((row + step_row, col))
            cells.append((row, col + step_col))
            row += step_row
            col += step_col
            i_row += 1
            i_col += 1
        elif decision < 0:
            row += step_row
            i_row += 1
        else:
            col += step_col
            i_col += 1
        cells.append((row, col))
    return cells


def path_length(points: Sequence[Point2D]) -> float:
    """Sum of segment lengths of a polyline."""
    return sum(distance(a, b) for a, b in zip(points, points[1:]))


def cells_to_world(grid_map: GridMap, cells: Sequence[Cell]) -> List[Point2D]:
    """Convert a cell path to cell-centre coordinates."""
    return [grid_map.cell_to_world(cell) for cell in cells]


def count_move_types(cells: Sequence[Cell]) -> Tuple[int, int]:
    """Return (straight, diagonal) counts of moves between neighbouring cells (table 7)."""
    straight = diagonal = 0
    for a, b in zip(cells, cells[1:]):
        d_row = abs(b[0] - a[0])
        d_col = abs(b[1] - a[1])
        if max(d_row, d_col) != 1:
            raise ValueError(f'Cells {a} and {b} are not neighbours')
        if d_row and d_col:
            diagonal += 1
        else:
            straight += 1
    return straight, diagonal


def count_turns(points: Sequence[Point2D], min_turn_angle: float) -> int:
    """Number of direction changes larger than min_turn_angle between consecutive segments."""
    headings = [math.atan2(b[1] - a[1], b[0] - a[0])
                for a, b in zip(points, points[1:]) if distance(a, b) > 0.0]
    return sum(1 for h1, h2 in zip(headings, headings[1:])
               if abs(normalize_angle(h2 - h1)) > min_turn_angle)
