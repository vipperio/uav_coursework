import pytest

from uav_mission.core.mission_messages import (
    PLAN_STATUS_BLOCKED, PLAN_STATUS_FAILED, PLAN_STATUS_PLANNED, PlanReport)
from uav_mission.core.mission_metrics import MissionMetricsRecorder


def plan(success=True, time_ms=5.0, expanded=40, is_replan=False):
    status = PLAN_STATUS_PLANNED if success else PLAN_STATUS_FAILED
    return PlanReport(1, status, is_replan, expanded_cells=expanded, planning_time_ms=time_ms,
                      path_length_m=4.8 if success else 0.0, straight_moves=2,
                      diagonal_moves=2, turn_count=2)


def test_empty_report():
    report = MissionMetricsRecorder().report()
    assert report.planned_path_length_m == 0.0 and report.plan_count == 0
    assert report.planning_time_max_ms == 0.0
    assert report.mission_duration_s is None and report.min_obstacle_distance_m is None
    assert report.max_waypoint_error_m is None and report.mean_waypoint_error_m is None
    assert report.success is False and report.waypoints_reached == 0


def test_initial_plans_feed_path_metrics_and_replans_are_counted():
    recorder = MissionMetricsRecorder()
    recorder.record_plan(plan(time_ms=5.0, expanded=40))
    recorder.record_plan(plan(time_ms=7.0, expanded=60, is_replan=True))
    recorder.record_plan(plan(success=False, time_ms=2.0, expanded=9, is_replan=True))
    recorder.record_plan(PlanReport(2, PLAN_STATUS_BLOCKED, False))
    report = recorder.report()
    assert report.planned_path_length_m == pytest.approx(4.8)
    assert (report.straight_moves, report.diagonal_moves) == (2, 2)
    assert report.turn_count == 2
    assert report.plan_count == 3 and report.replan_count == 1
    assert report.planning_time_total_ms == 14.0 and report.planning_time_max_ms == 7.0
    assert report.expanded_cells_total == 109
    assert [entry['success'] for entry in report.plans] == [True, True, False]


def test_travelled_distance_obstacle_distance_and_waypoints():
    recorder = MissionMetricsRecorder(min_travel_step=0.5)
    for position in [(0.0, 0.0), (0.0, 0.2), (3.0, 4.0), (3.0, 4.3), (3.0, 4.6), (3.0, 5.2)]:
        recorder.record_position(position)
    for value in [2.0, None, float('inf'), 0.9, 1.5]:
        recorder.record_obstacle_distance(value)
    first = recorder.record_waypoint(0, (1.0, 1.0), (1.1, 1.0))
    recorder.record_waypoint(1, (2.0, 2.0), (2.0, 2.3))
    recorder.mark_mission_start(100.0)
    recorder.mark_mission_end(160.5, success=True)
    report = recorder.report()
    # 0.2 and 0.3 m steps are jitter below min_travel_step and wait until they add up.
    assert report.travelled_distance_m == pytest.approx(5.0 + 0.6 + 0.6)
    assert report.min_obstacle_distance_m == 0.9
    assert first.error == pytest.approx(0.1)
    assert report.max_waypoint_error_m == pytest.approx(0.3)
    assert report.mean_waypoint_error_m == pytest.approx(0.2)
    assert report.waypoints_reached == 2
    assert report.mission_duration_s == 60.5 and report.success is True
    exported = report.to_dict()
    assert exported['waypoint_errors'][1]['index'] == 1
    assert exported['success'] is True
