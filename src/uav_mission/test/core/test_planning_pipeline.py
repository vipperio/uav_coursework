import pytest

from uav_mission.core.mission_config import MapSettings, SmoothingSettings
from uav_mission.core.mission_messages import PLAN_STATUS_BLOCKED
from uav_mission.core.path_smoothing import SmoothingMode
from uav_mission.core.path_validation import PathValidationResult
from uav_mission.core.planners.planner_factory import PlannerSettings
from uav_mission.core.planning_pipeline import (
    PlanningPipeline, PlanningSettings, blocked_path_report)

from conftest import map_from_ascii

OPEN_ROOM = '''
    ..........
    ..........
    ..........
    ..........
    ..........
'''

WALL = '''
    ..........
    ....#.....
    ....#.....
    ....#.....
    ..........
'''


class StepClock:
    """Each call advances by 1 ms."""

    def __init__(self):
        self.now = 0.0

    def __call__(self):
        self.now += 0.001
        return self.now


def make_pipeline(margin=0.0, allowance=0.0, overlay=True, smoothing='until_converged',
                  start_radius=1.0, goal_radius=0.0):
    settings = PlanningSettings(
        PlannerSettings('astar', 8, 'diagonal', 1.0),
        MapSettings(65, True, 3.0, margin, allowance, overlay, 4.0),
        SmoothingSettings(SmoothingMode(smoothing), 10), start_radius, 0.05, goal_radius)
    return PlanningPipeline(settings, StepClock())


def test_straight_plan_in_open_room_ends_exactly_at_goal():
    outcome = make_pipeline().plan(map_from_ascii(OPEN_ROOM), [], (0.3, 2.4), (8.7, 2.6), 7)
    report = outcome.report
    assert report.success and report.request_id == 7 and not report.is_replan
    assert outcome.path == ((0.3, 2.4), (8.7, 2.6))
    assert report.straight_moves == 8 and report.diagonal_moves == 0
    assert report.turn_count == 0 and report.waypoint_count == 2
    assert report.path_length_m == pytest.approx(8.4024, abs=1e-3)
    assert report.planning_time_ms > report.search_time_ms > 0.0
    assert report.expanded_cells > 0


def test_wall_is_bypassed_with_turns():
    outcome = make_pipeline().plan(map_from_ascii(WALL), [], (2.5, 2.5), (7.5, 2.5), 1)
    assert outcome.report.success and not outcome.report.is_replan
    assert len(outcome.path) > 2 and outcome.report.turn_count >= 1
    assert outcome.report.diagonal_moves > 0


def test_second_plan_to_the_same_goal_is_a_replan_but_failures_are_not_counted():
    pipeline = make_pipeline()
    enclosed = map_from_ascii(WALL).with_marked_obstacles([(7.5, 1.5), (7.5, 3.5)])
    goal = (7.5, 2.5)
    assert not pipeline.plan(enclosed, [(6.5, 2.5), (8.5, 2.5), (6.5, 1.5), (8.5, 1.5),
                                        (6.5, 3.5), (8.5, 3.5)],
                             (0.5, 0.5), goal, 1).report.success
    first = pipeline.plan(map_from_ascii(WALL), [], (0.5, 0.5), goal, 2).report
    second = pipeline.plan(map_from_ascii(WALL), [], (1.5, 0.5), goal, 3).report
    other = pipeline.plan(map_from_ascii(WALL), [], (1.5, 0.5), (9.5, 0.5), 4).report
    assert not first.is_replan and second.is_replan and not other.is_replan


def test_scan_overlay_blocks_the_straight_line_and_can_be_disabled():
    points = [(4.5, 1.5), (4.5, 2.5), (4.5, 3.5)]
    with_overlay = make_pipeline().plan(map_from_ascii(OPEN_ROOM), points, (2.5, 2.5),
                                        (7.5, 2.5), 1)
    assert len(with_overlay.path) > 2
    without = make_pipeline(overlay=False).plan(map_from_ascii(OPEN_ROOM), points,
                                                (2.5, 2.5), (7.5, 2.5), 1)
    assert len(without.path) == 2


def test_blocked_goal_fails_without_search():
    outcome = make_pipeline().plan(map_from_ascii(WALL), [], (0.5, 0.5), (4.5, 2.5), 2)
    assert not outcome.report.success and outcome.path == ()
    assert 'goal' in outcome.report.failure_reason
    assert outcome.report.expanded_cells == 0


def test_unreachable_goal_reports_search_effort():
    enclosed = '''
        ..........
        ......###.
        ......#.#.
        ......###.
        ..........
    '''
    outcome = make_pipeline().plan(map_from_ascii(enclosed), [], (0.5, 0.5), (7.5, 2.5), 3)
    assert not outcome.report.success
    assert outcome.report.expanded_cells > 0 and outcome.report.failure_reason


def test_start_inside_inflation_is_moved_to_nearest_free_cell():
    # Inflation 1 m around the wall: cells next to it are blocked, the start is one of them.
    outcome = make_pipeline(allowance=1.0).plan(map_from_ascii(WALL), [], (3.5, 2.5),
                                                (0.5, 2.5), 4)
    assert outcome.report.success
    assert outcome.path[0] == (3.5, 2.5) and outcome.path[1] == (2.5, 2.5)
    assert outcome.path[-1] == (0.5, 2.5)


def test_start_deep_inside_obstacle_fails():
    outcome = make_pipeline(allowance=1.0, start_radius=0.0).plan(
        map_from_ascii(WALL), [], (3.5, 2.5), (0.5, 2.5), 5)
    assert not outcome.report.success and 'start' in outcome.report.failure_reason


def test_check_path_uses_margin_without_allowance_and_skips_leading_cells():
    pipeline = make_pipeline(margin=0.0, allowance=1.0)
    grid_map = map_from_ascii(WALL)
    beside_wall = [(0.5, 0.5), (9.5, 0.5)]
    # With the allowance the row y = 0.5 would be blocked; validation uses the margin only.
    assert pipeline.check_path(grid_map, [], beside_wall, (0.5, 0.5)).is_valid
    crossing = [(0.5, 2.5), (9.5, 2.5)]
    result = pipeline.check_path(grid_map, [], crossing, (1.0, 2.5))
    assert not result.is_valid
    new_obstacle = pipeline.check_path(grid_map, [(6.5, 0.5)], beside_wall, (1.0, 0.5))
    assert not new_obstacle.is_valid


def test_blocked_path_report():
    report = blocked_path_report(3, (1.0, 2.0), (5.0, 5.0),
                                 PathValidationResult(False, 1, (2, 4)))
    assert report.status == PLAN_STATUS_BLOCKED and not report.success
    assert '(2, 4)' in report.failure_reason and report.goal == (5.0, 5.0)


@pytest.mark.parametrize('goal_radius', [0.0, 0.5, 0.85, 0.95, 1.5])
def test_goal_just_inside_the_planning_zone_is_moved_to_the_nearest_free_cell(goal_radius):
    # Wall cells x 4..5 (1 m cells), inflation 1.0: the cell x 5..6 is blocked; the goal
    # (5.6; 2.5) is 0.9 m from the centre of the free cell (6.5; 2.5).
    outcome = make_pipeline(margin=1.0, goal_radius=goal_radius).plan(
        map_from_ascii(WALL), [], (9.5, 0.5), (5.6, 2.5), 3)
    report = outcome.report
    if goal_radius < 0.9:
        assert not report.success and report.goal_blocked and report.path_end is None
        assert 'safety margin' in report.failure_reason
        return
    assert report.success and not report.goal_blocked
    assert outcome.path[-1] == report.path_end == (6.5, 2.5)
    assert report.goal_shift_m == pytest.approx(0.9) and report.goal == (5.6, 2.5)


def test_goal_outside_the_map_is_not_reported_as_a_blocked_checkpoint():
    report = make_pipeline(goal_radius=1.0).plan(
        map_from_ascii(OPEN_ROOM), [], (0.5, 0.5), (50.0, 0.5), 1).report
    assert not report.success and not report.goal_blocked
    assert 'outside the map' in report.failure_reason


def test_free_goal_is_not_moved():
    report = make_pipeline(goal_radius=1.0).plan(
        map_from_ascii(OPEN_ROOM), [], (0.5, 0.5), (8.7, 2.6), 1).report
    assert report.success and report.goal_shift_m == 0.0 and report.path_end == (8.7, 2.6)
