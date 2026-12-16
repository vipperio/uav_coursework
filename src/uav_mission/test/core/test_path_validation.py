import pytest

from uav_mission.core.path_validation import remaining_path, validate_path

from conftest import grid_from_ascii

EMPTY = '''
    ......
    ......
    ......
'''

BLOCKED = '''
    ......
    ...#..
    ......
'''


def test_valid_path_on_unchanged_map():
    grid = grid_from_ascii(EMPTY)
    result = validate_path(grid, [(0.5, 1.5), (5.5, 1.5)])
    assert result.is_valid and result.blocked_segment_index is None


def test_new_obstacle_on_path_is_detected():
    grid = grid_from_ascii(BLOCKED)
    path = [(0.5, 0.5), (0.5, 1.5), (5.5, 1.5), (5.5, 2.5)]
    result = validate_path(grid, path)
    assert not result.is_valid
    assert result.blocked_segment_index == 1 and result.blocked_cell == (1, 3)


def test_segments_already_flown_are_skipped():
    grid = grid_from_ascii(BLOCKED)
    path = [(0.5, 1.5), (5.5, 1.5), (5.5, 2.5)]
    assert validate_path(grid, path, first_segment=1).is_valid


def test_leaving_the_map_counts_as_blocked():
    grid = grid_from_ascii(EMPTY)
    result = validate_path(grid, [(0.5, 0.5), (8.0, 0.5)])
    assert not result.is_valid and result.blocked_cell == (0, 6)


def test_single_point_path_is_valid():
    assert validate_path(grid_from_ascii(EMPTY), [(0.5, 0.5)]).is_valid


def test_leading_blocked_cells_can_be_skipped_but_later_ones_cannot():
    grid = grid_from_ascii(BLOCKED)
    leaving = [(3.5, 1.5), (5.5, 1.5)]
    assert not validate_path(grid, leaving).is_valid
    assert validate_path(grid, leaving, skip_leading_blocked=True).is_valid
    crossing = [(0.5, 1.5), (5.5, 1.5)]
    assert not validate_path(grid, crossing, skip_leading_blocked=True).is_valid


def test_remaining_path_starts_at_drone_and_keeps_vertices_ahead():
    path = [(0.0, 0.0), (2.0, 0.0), (2.0, 2.0), (4.0, 2.0)]
    assert remaining_path(path, (2.1, 1.0)) == [(2.1, 1.0), (2.0, 2.0), (4.0, 2.0)]
    assert remaining_path(path, (0.5, 0.1)) == [(0.5, 0.1), (2.0, 0.0), (2.0, 2.0),
                                                (4.0, 2.0)]
    assert remaining_path([(1.0, 1.0)], (0.0, 0.0)) == [(0.0, 0.0), (1.0, 1.0)]
    assert remaining_path([], (0.0, 0.0)) == pytest.approx([(0.0, 0.0)])
