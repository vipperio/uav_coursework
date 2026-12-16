import numpy as np
import pytest

from uav_mission.core.traversability import (
    TraversabilityGrid, inflate_obstacles, inflation_offsets)

from conftest import grid_from_ascii, map_from_ascii


def test_inflation_offsets_form_a_disc():
    assert inflation_offsets(0.0, 0.05) == [(0, 0)]
    offsets = inflation_offsets(1.0, 1.0)
    assert sorted(offsets) == sorted([(0, 0), (1, 0), (-1, 0), (0, 1), (0, -1)])
    # 0.7 / 0.05 is not exactly 14 in floating point; the epsilon keeps the full radius.
    assert (14, 0) in inflation_offsets(0.7, 0.05)
    assert (10, 10) not in inflation_offsets(0.7, 0.05)


def test_negative_radius_is_rejected():
    with pytest.raises(ValueError):
        inflation_offsets(-0.1, 0.05)


def test_inflate_obstacles_marks_disc_and_clips_at_borders():
    occupied = np.zeros((5, 5), dtype=bool)
    occupied[0, 0] = True
    occupied[2, 4] = True
    inflated = inflate_obstacles(occupied, 1.5, 1.0)
    assert inflated[0, 0] and inflated[1, 1] and inflated[0, 1] and not inflated[2, 2]
    assert inflated[2, 3] and inflated[3, 3] and inflated[1, 3] and not inflated[2, 1]
    assert not occupied[1, 1], 'input must not be modified'


def test_from_map_inflates_occupied_and_handles_unknown():
    picture = '''
        ?....
        .....
        ..#..
        .....
    '''
    grid = grid_from_ascii(picture, safety_margin=1.0, allow_unknown=True, unknown_cost=2.5)
    assert grid.rows == 4 and grid.cols == 5
    assert grid.is_blocked((1, 2)) and grid.is_blocked((2, 2)) and grid.is_blocked((1, 1))
    assert not grid.is_blocked((0, 0)) and not grid.is_blocked((1, 0))
    assert not grid.is_blocked((3, 0))
    assert grid.step_cost_factor((3, 0)) == 2.5
    assert grid.step_cost_factor((0, 0)) == 1.0
    assert grid.blocked_mask.sum() == 5


def test_unknown_cells_blocked_when_not_allowed():
    grid = grid_from_ascii('?.\n..', allow_unknown=False)
    assert grid.is_blocked((1, 0)) and not grid.is_blocked((0, 0))


def test_outside_is_blocked():
    grid = grid_from_ascii('..\n..')
    assert grid.is_blocked((-1, 0)) and grid.is_blocked((0, 2))
    assert not grid.contains((2, 2))


def test_invalid_masks_and_cost_factor():
    grid_map = map_from_ascii('..\n..')
    good = np.zeros((2, 2), dtype=bool)
    with pytest.raises(ValueError, match='match'):
        TraversabilityGrid(grid_map, np.zeros((3, 2), dtype=bool), good, 1.0)
    with pytest.raises(ValueError, match='match'):
        TraversabilityGrid(grid_map, good, np.zeros((2, 3), dtype=bool), 1.0)
    with pytest.raises(ValueError, match='>= 1'):
        TraversabilityGrid(grid_map, good, good, 0.5)


def test_find_nearest_free_cell():
    picture = '''
        .....
        .###.
        .###.
        .###.
    '''
    grid = grid_from_ascii(picture)
    assert grid.find_nearest_free_cell((3, 0), 2) == (3, 0)
    assert grid.find_nearest_free_cell((1, 2), 1) is None
    # Several free cells at distance 2; the first one found at the minimum distance is kept.
    assert grid.find_nearest_free_cell((1, 2), 2) == (1, 0)
    # Ring 1 around (1, 1) has free cells at distance 1 and sqrt(2); the closer one wins.
    assert grid.find_nearest_free_cell((1, 1), 1) == (1, 0)
