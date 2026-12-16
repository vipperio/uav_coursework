import pytest

from uav_mission.core.path_smoothing import (
    SmoothingMode, has_line_of_sight, remove_collinear_points, shortcut_pass, smooth_path)
from uav_mission.core.planners.planner_factory import PlannerSettings, create_planner

from conftest import grid_from_ascii

ROOM = '''
    ..........
    ..........
    ...####...
    ...####...
    ..........
    ..........
'''


def test_line_of_sight():
    grid = grid_from_ascii(ROOM)
    assert has_line_of_sight(grid, (0, 0), (0, 9))
    assert not has_line_of_sight(grid, (2, 0), (2, 9))
    # Passing exactly through the obstacle corner is not line of sight.
    assert not has_line_of_sight(grid, (1, 1), (4, 4))


def test_remove_collinear_points():
    cells = [(0, 0), (0, 1), (0, 2), (1, 3), (2, 4), (2, 5)]
    assert remove_collinear_points(cells) == [(0, 0), (0, 2), (2, 4), (2, 5)]
    assert remove_collinear_points([(0, 0), (0, 1)]) == [(0, 0), (0, 1)]
    # A reversal is a direction change even though the points are collinear.
    assert remove_collinear_points([(0, 0), (0, 1), (0, 0)]) == [(0, 0), (0, 1), (0, 0)]


def test_shortcut_pass_short_paths_untouched():
    grid = grid_from_ascii(ROOM)
    assert shortcut_pass(grid, [(0, 0), (5, 9)]) == [(0, 0), (5, 9)]


def plan_room_path():
    grid = grid_from_ascii(ROOM)
    planner = create_planner(PlannerSettings('astar', 8, 'diagonal', 1.0))
    result = planner.plan(grid, (0, 0), (5, 9))
    assert result.success
    return grid, list(result.cells)


def assert_collision_free(grid, points):
    for a, b in zip(points, points[1:]):
        assert has_line_of_sight(grid, a, b)


def test_modes_produce_progressively_shorter_paths():
    grid, cells = plan_room_path()
    disabled = smooth_path(grid, cells, SmoothingMode.DISABLED, 10)
    single = smooth_path(grid, cells, SmoothingMode.SINGLE_PASS, 10)
    converged = smooth_path(grid, cells, SmoothingMode.UNTIL_CONVERGED, 10)
    assert disabled == remove_collinear_points(cells)
    assert len(disabled) >= len(single) >= len(converged)
    for points in (disabled, single, converged):
        assert points[0] == (0, 0) and points[-1] == (5, 9)
        assert_collision_free(grid, points)
    assert smooth_path(grid, converged, SmoothingMode.SINGLE_PASS, 10) == converged


def test_single_pass_differs_from_converged():
    # After the first pass the kept corner (3, 4) is seen past by the start point,
    # so a second pass removes it; one iteration leaves it in place.
    grid = grid_from_ascii('''
        ........
        ##..#...
        .......#
        #....#..
        ...#....
        ...#....
    ''')
    cells = create_planner(PlannerSettings('astar', 8, 'diagonal', 1.0)).plan(
        grid, (0, 0), (5, 7)).cells
    single = smooth_path(grid, cells, SmoothingMode.SINGLE_PASS, 10)
    converged = smooth_path(grid, cells, SmoothingMode.UNTIL_CONVERGED, 10)
    assert single == [(0, 0), (3, 4), (5, 7)]
    assert converged == [(0, 0), (5, 7)]
    assert_collision_free(grid, single)
    assert_collision_free(grid, converged)


def test_iteration_limit_stops_smoothing():
    grid, cells = plan_room_path()
    limited = smooth_path(grid, cells, SmoothingMode.UNTIL_CONVERGED, 1)
    assert limited == smooth_path(grid, cells, SmoothingMode.SINGLE_PASS, 1)
    assert limited == [(0, 0), (4, 2), (5, 9)]


def test_invalid_iteration_limit():
    grid, cells = plan_room_path()
    with pytest.raises(ValueError):
        smooth_path(grid, cells, SmoothingMode.SINGLE_PASS, 0)


def test_mode_values_match_configuration_strings():
    assert SmoothingMode('until_converged') is SmoothingMode.UNTIL_CONVERGED
