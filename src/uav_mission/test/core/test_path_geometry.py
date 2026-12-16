import math

import pytest

from uav_mission.core.path_geometry import (
    cells_on_segment, cells_to_world, count_move_types, count_turns, path_length)

from conftest import map_from_ascii


def test_supercover_horizontal_vertical_and_single_cell():
    assert cells_on_segment((0, 0), (0, 3)) == [(0, 0), (0, 1), (0, 2), (0, 3)]
    assert cells_on_segment((3, 1), (1, 1)) == [(3, 1), (2, 1), (1, 1)]
    assert cells_on_segment((2, 2), (2, 2)) == [(2, 2)]


def test_supercover_exact_diagonal_includes_both_corner_cells():
    assert cells_on_segment((0, 0), (2, 2)) == [
        (0, 0), (1, 0), (0, 1), (1, 1), (2, 1), (1, 2), (2, 2)]


def test_supercover_shallow_line_touches_every_crossed_cell():
    cells = cells_on_segment((0, 0), (1, 4))
    assert cells == [(0, 0), (0, 1), (0, 2), (1, 2), (1, 3), (1, 4)]
    # (0, 0) -> (1, 3) crosses the row boundary exactly at a corner: both sides included.
    assert cells_on_segment((0, 0), (1, 3)) == [
        (0, 0), (0, 1), (1, 1), (0, 2), (1, 2), (1, 3)]
    reverse = cells_on_segment((1, 4), (0, 0))
    assert set(reverse) == set(cells)


def test_path_length():
    assert path_length([]) == 0.0
    assert path_length([(0.0, 0.0)]) == 0.0
    assert path_length([(0.0, 0.0), (3.0, 4.0), (3.0, 6.0)]) == 7.0


def test_cells_to_world_uses_centres():
    grid = map_from_ascii('...\n...', resolution=0.5)
    assert cells_to_world(grid, [(0, 0), (1, 2)]) == [(0.25, 0.25), (1.25, 0.75)]


def test_count_move_types():
    cells = [(0, 0), (0, 1), (1, 2), (2, 3), (2, 4), (1, 4)]
    assert count_move_types(cells) == (3, 2)
    assert count_move_types([(0, 0)]) == (0, 0)


def test_count_move_types_rejects_non_neighbours():
    with pytest.raises(ValueError, match='not neighbours'):
        count_move_types([(0, 0), (0, 2)])
    with pytest.raises(ValueError, match='not neighbours'):
        count_move_types([(0, 0), (0, 0)])


def test_count_turns_ignores_small_changes_and_duplicates():
    points = [(0.0, 0.0), (1.0, 0.0), (1.0, 0.0), (2.0, 0.01), (2.0, 1.0), (1.0, 2.0)]
    assert count_turns(points, math.radians(5)) == 2
    assert count_turns(points, math.radians(60)) == 1
    assert count_turns([(0.0, 0.0), (1.0, 0.0)], 0.1) == 0
