"""Path shortening and smoothing with obstacle checks (methodology 8.3).

Modes: disabled (only collinear points dropped, geometry unchanged), single_pass (one
shortcut pass), until_converged (shortcut passes until the path stops changing).
"""

from enum import Enum
from typing import List, Sequence

from .grid_map import Cell
from .path_geometry import cells_on_segment
from .traversability import TraversabilityGrid


class SmoothingMode(str, Enum):
    """How aggressively the planner path is shortened."""

    DISABLED = 'disabled'
    SINGLE_PASS = 'single_pass'
    UNTIL_CONVERGED = 'until_converged'


def has_line_of_sight(grid: TraversabilityGrid, start: Cell, end: Cell) -> bool:
    """True if no cell touched by the straight segment is blocked."""
    return not any(grid.is_blocked(cell) for cell in cells_on_segment(start, end))


def remove_collinear_points(cells: Sequence[Cell]) -> List[Cell]:
    """Keep only the end points and the cells where the step direction changes."""
    if len(cells) < 3:
        return list(cells)
    kept = [cells[0]]
    for previous, current, following in zip(cells, cells[1:], cells[2:]):
        first = (current[0] - previous[0], current[1] - previous[1])
        second = (following[0] - current[0], following[1] - current[1])
        if first[0] * second[1] != first[1] * second[0] or (
                first[0] * second[0] + first[1] * second[1] < 0):
            kept.append(current)
    kept.append(cells[-1])
    return kept


def shortcut_pass(grid: TraversabilityGrid, points: Sequence[Cell]) -> List[Cell]:
    """One left-to-right pass dropping every point whose neighbours see each other."""
    if len(points) < 3:
        return list(points)
    kept = [points[0]]
    for index in range(1, len(points) - 1):
        if not has_line_of_sight(grid, kept[-1], points[index + 1]):
            kept.append(points[index])
    kept.append(points[-1])
    return kept


def smooth_path(grid: TraversabilityGrid, cells: Sequence[Cell], mode: SmoothingMode,
                max_iterations: int) -> List[Cell]:
    """Shorten a planner path according to mode; never adds an obstacle crossing."""
    if max_iterations < 1:
        raise ValueError('max_iterations must be at least 1')
    points = remove_collinear_points(cells)
    if mode is SmoothingMode.DISABLED:
        return points
    iterations = 1 if mode is SmoothingMode.SINGLE_PASS else max_iterations
    for _ in range(iterations):
        shortened = shortcut_pass(grid, points)
        if shortened == points:
            break
        points = shortened
    return points
