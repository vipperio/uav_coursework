import itertools
import math

import pytest

from uav_mission.core.planners.graph_search_planner import GraphSearchPlanner
from uav_mission.core.planners.heuristics import (
    diagonal_distance, euclidean_distance, get_heuristic, manhattan_distance, zero_heuristic)
from uav_mission.core.planners.neighborhoods import (
    EIGHT_CONNECTED, FOUR_CONNECTED, get_neighborhood)
from uav_mission.core.planners.planner_factory import (
    AStarPlanner, DijkstraPlanner, PLANNER_BUILDERS, PlannerSettings, WeightedAStarPlanner,
    create_planner, register_planner)
from uav_mission.core.planners.planner_interface import PathPlanner, PlanResult

from conftest import grid_from_ascii

SQRT2 = math.sqrt(2.0)
ASTAR_B = PlannerSettings('astar', 8, 'diagonal', 1.0)

OPEN_5x5 = '''
    .....
    .....
    .....
    .....
    .....
'''

WALL_WITH_GAP = '''
    ..........
    ..........
    #######.##
    ..........
    ..........
'''


def fake_clock(step=0.001):
    ticks = itertools.count()
    return lambda: next(ticks) * step


def assert_path_is_connected(grid, cells):
    for a, b in zip(cells, cells[1:]):
        assert max(abs(a[0] - b[0]), abs(a[1] - b[1])) == 1
        assert not grid.is_blocked(b)


# --- heuristics -------------------------------------------------------------------------

def test_heuristic_values():
    a, b = (0, 0), (3, 4)
    assert manhattan_distance(a, b) == 7.0
    assert diagonal_distance(a, b) == pytest.approx(1 + 3 * SQRT2)
    assert euclidean_distance(a, b) == 5.0
    assert zero_heuristic(a, b) == 0.0


def test_get_heuristic():
    assert get_heuristic('diagonal') is diagonal_distance
    with pytest.raises(ValueError, match='Unknown heuristic'):
        get_heuristic('chebyshev')


# --- neighbourhoods ---------------------------------------------------------------------

def test_get_neighborhood():
    assert get_neighborhood(4) is FOUR_CONNECTED and get_neighborhood(8) is EIGHT_CONNECTED
    with pytest.raises(ValueError, match='Unsupported'):
        get_neighborhood(6)


def test_eight_connected_on_open_grid():
    grid = grid_from_ascii(OPEN_5x5)
    neighbours = dict(EIGHT_CONNECTED.neighbors(grid, (2, 2)))
    assert len(neighbours) == 8
    assert neighbours[(3, 3)] == pytest.approx(SQRT2) and neighbours[(2, 3)] == 1.0
    assert len(dict(FOUR_CONNECTED.neighbors(grid, (2, 2)))) == 4
    assert len(dict(EIGHT_CONNECTED.neighbors(grid, (0, 0)))) == 3


def test_diagonal_through_obstacle_corner_is_forbidden():
    grid = grid_from_ascii('''
        ...
        .#.
        ...
    ''')
    neighbours = dict(EIGHT_CONNECTED.neighbors(grid, (0, 0)))
    assert set(neighbours) == {(1, 0), (0, 1)}  # (1, 1) blocked; no corner cutting


def test_diagonal_between_two_blocked_cells_is_forbidden():
    grid = grid_from_ascii('''
        .#
        #.
    ''')
    assert dict(EIGHT_CONNECTED.neighbors(grid, (0, 1))) == {}
    assert dict(EIGHT_CONNECTED.neighbors(grid, (1, 0))) == {}


# --- graph search -----------------------------------------------------------------------

def test_astar_straight_line_and_statistics():
    grid = grid_from_ascii(OPEN_5x5)
    result = create_planner(ASTAR_B, clock=fake_clock()).plan(grid, (0, 0), (0, 4))
    assert result.success and result.failure_reason == ''
    assert result.cells == ((0, 0), (0, 1), (0, 2), (0, 3), (0, 4))
    assert result.path_cost == 4.0
    assert result.expanded_cells == 5          # perfect heuristic: only the path is expanded
    assert result.planning_time_ms == pytest.approx(1.0)


def test_astar_diagonal_cost_is_sqrt2():
    grid = grid_from_ascii(OPEN_5x5)
    result = create_planner(ASTAR_B).plan(grid, (0, 0), (4, 4))
    assert result.path_cost == pytest.approx(4 * SQRT2)
    assert len(result.cells) == 5


def test_start_equals_goal():
    grid = grid_from_ascii(OPEN_5x5)
    result = create_planner(ASTAR_B).plan(grid, (2, 2), (2, 2))
    assert result.success and result.cells == ((2, 2),) and result.path_cost == 0.0


def test_path_goes_through_gap():
    grid = grid_from_ascii(WALL_WITH_GAP)
    result = create_planner(ASTAR_B).plan(grid, (0, 0), (4, 0))
    assert result.success
    assert (2, 7) in result.cells
    assert_path_is_connected(grid, result.cells)


@pytest.mark.parametrize('start, goal, reason', [
    ((0, 0), (9, 9), 'Goal cell (9, 9) is outside'),
    ((-1, 0), (0, 0), 'Start cell (-1, 0) is outside'),
    ((2, 0), (0, 0), 'Start cell (2, 0) is blocked'),
    ((0, 0), (2, 1), 'Goal cell (2, 1) is blocked'),
])
def test_invalid_endpoints(start, goal, reason):
    grid = grid_from_ascii(WALL_WITH_GAP)
    result = create_planner(ASTAR_B).plan(grid, start, goal)
    assert not result.success and reason in result.failure_reason
    assert result.cells == () and result.expanded_cells == 0 and math.isinf(result.path_cost)


def test_no_path_reports_expanded_cells():
    grid = grid_from_ascii('''
        ..#..
        ..#..
        ..#..
    ''')
    result = create_planner(ASTAR_B).plan(grid, (1, 0), (1, 4))
    assert not result.success and 'No path' in result.failure_reason
    assert result.expanded_cells == 6


def test_corner_squeeze_is_not_passable_with_eight_neighbours():
    grid = grid_from_ascii('''
        ..#
        .#.
        #..
    ''')
    result = create_planner(ASTAR_B).plan(grid, (2, 0), (0, 2))
    assert result.success is False


def test_unknown_cells_are_avoided_when_expensive():
    picture = '''
        .....
        ?????
        .....
    '''
    cheap = grid_from_ascii(picture, unknown_cost=1.0)
    expensive = grid_from_ascii(picture, unknown_cost=10.0)
    planner = create_planner(PlannerSettings('astar', 4, 'manhattan', 1.0))
    straight = planner.plan(cheap, (1, 0), (1, 4))
    assert straight.path_cost == 4.0
    detour = planner.plan(expensive, (1, 0), (1, 4))
    assert detour.success and all(cell[0] != 1 for cell in detour.cells[1:-1])
    # Detour: 1 (into row 0) + 4 along it + 10 (into the unknown goal) = 15 < 4 x 10.
    assert detour.path_cost == pytest.approx(15.0)


def test_all_algorithms_find_equal_optimal_cost_and_dijkstra_expands_most():
    grid = grid_from_ascii(WALL_WITH_GAP)
    results = {}
    for settings in (ASTAR_B, PlannerSettings('dijkstra', 8, 'none', 0.0),
                     PlannerSettings('weighted_astar', 8, 'diagonal', 1.5)):
        results[settings.algorithm] = create_planner(settings).plan(grid, (0, 0), (4, 0))
    assert results['astar'].path_cost == pytest.approx(results['dijkstra'].path_cost)
    assert results['weighted_astar'].path_cost >= results['astar'].path_cost - 1e-9
    assert results['dijkstra'].expanded_cells > results['astar'].expanded_cells
    assert results['weighted_astar'].expanded_cells <= results['astar'].expanded_cells


def test_four_connected_manhattan_planner_uses_no_diagonals():
    grid = grid_from_ascii(OPEN_5x5)
    planner = create_planner(PlannerSettings('astar', 4, 'manhattan', 1.0))
    result = planner.plan(grid, (0, 0), (3, 2))
    assert result.path_cost == 5.0
    assert all(a[0] == b[0] or a[1] == b[1] for a, b in zip(result.cells, result.cells[1:]))


def test_expensive_unknown_shortcut_loses_to_longer_free_route():
    picture = '''
        ...
        ?#.
        ...
    '''
    grid = grid_from_ascii(picture, unknown_cost=6.0)
    planner = create_planner(PlannerSettings('dijkstra', 4, 'none', 0.0))
    result = planner.plan(grid, (0, 0), (2, 0))
    assert result.path_cost == pytest.approx(6.0)
    assert (1, 0) not in result.cells


def test_negative_weight_is_rejected():
    with pytest.raises(ValueError, match='negative'):
        GraphSearchPlanner(EIGHT_CONNECTED, zero_heuristic, -1.0)


# --- factory ----------------------------------------------------------------------------

def test_factory_creates_expected_types():
    assert isinstance(create_planner(ASTAR_B), AStarPlanner)
    weighted = create_planner(PlannerSettings('weighted_astar', 8, 'diagonal', 1.5))
    assert isinstance(weighted, WeightedAStarPlanner) and weighted.heuristic_weight == 1.5
    dijkstra = create_planner(PlannerSettings('dijkstra', 8, 'diagonal', 1.0))
    assert isinstance(dijkstra, DijkstraPlanner)
    assert dijkstra.heuristic is zero_heuristic and dijkstra.heuristic_weight == 0.0
    assert isinstance(dijkstra, PathPlanner)


@pytest.mark.parametrize('settings, message', [
    (PlannerSettings('astar', 8, 'diagonal', 1.5), 'weight = 1.0'),
    (PlannerSettings('weighted_astar', 8, 'diagonal', 1.0), '> 1.0'),
    (PlannerSettings('rrt', 8, 'diagonal', 1.0), 'Unknown planning algorithm'),
    (PlannerSettings('astar', 6, 'diagonal', 1.0), 'Unsupported'),
    (PlannerSettings('astar', 8, 'foo', 1.0), 'Unknown heuristic'),
])
def test_factory_rejects_invalid_settings(settings, message):
    with pytest.raises(ValueError, match=message):
        create_planner(settings)


def test_register_new_planner_without_changing_existing_code():
    class StraightLinePlanner(PathPlanner):
        name = 'straight_line'

        def plan(self, grid, start, goal):
            return PlanResult(True, (start, goal), 0, 0.0, 1.0)

    register_planner('straight_line', lambda settings, clock: StraightLinePlanner())
    try:
        planner = create_planner(PlannerSettings('straight_line', 8, 'none', 0.0))
        assert planner.plan(None, (0, 0), (1, 1)).cells == ((0, 0), (1, 1))
        with pytest.raises(ValueError, match='already registered'):
            register_planner('straight_line', lambda settings, clock: StraightLinePlanner())
    finally:
        del PLANNER_BUILDERS['straight_line']


def test_abstract_interface_cannot_be_instantiated():
    with pytest.raises(TypeError):
        PathPlanner()
