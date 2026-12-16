import json

import pytest

from uav_mission.core.mission_messages import (
    Event, PLAN_STATUS_BLOCKED, PLAN_STATUS_FAILED, PLAN_STATUS_PLANNED, PlanReport,
    point_list)


def test_plan_report_round_trip():
    report = PlanReport(3, PLAN_STATUS_PLANNED, False, (0.0, 1.0), (2.5, -1.0),
                        expanded_cells=120, search_time_ms=4.5, planning_time_ms=9.0,
                        path_length_m=3.2, straight_moves=10, diagonal_moves=4,
                        turn_count=1, waypoint_count=3)
    restored = PlanReport.from_json(report.to_json())
    assert restored == report
    assert restored.success


def test_plan_report_without_points_and_with_extra_keys():
    text = json.dumps({'request_id': 1, 'status': PLAN_STATUS_FAILED, 'is_replan': True,
                       'failure_reason': 'no path', 'unexpected': 1})
    report = PlanReport.from_json(text)
    assert report.start is None and report.goal is None
    assert not report.success
    assert not PlanReport(1, PLAN_STATUS_BLOCKED, False).success


def test_plan_report_rejects_unknown_status():
    with pytest.raises(ValueError):
        PlanReport(1, 'maybe', False)


def test_event_round_trip():
    event = Event('waypoint_reached', 12.5, {'index': 2, 'error': 0.1})
    restored = Event.from_json(event.to_json())
    assert restored == event


@pytest.mark.parametrize('text', ['[]', '{"kind": "x"}', '{"time": 1.0}'])
def test_event_requires_kind_and_time(text):
    with pytest.raises(ValueError):
        Event.from_json(text)


def test_point_list():
    assert point_list([[1, 2], [3.5, 4]]) == ((1.0, 2.0), (3.5, 4.0))
