import pytest

from uav_mission.core.mission_route import (
    MissionRoute, RouteOffset, WaypointArrivalMonitor, WaypointSequencer, waypoint_error)

OFFSETS_X = [1.0, 2.0, 3.0, 4.0]
OFFSETS_Y = [0.5, -0.5, 0.0, 1.0]


def test_targets_follow_formulas_3_and_4():
    route = MissionRoute.from_offset_lists(OFFSETS_X, OFFSETS_Y)
    targets = route.targets_from_start((10.0, 2.0))
    assert targets == pytest.approx([(9.0, 1.5), (8.0, 2.5), (7.0, 2.0), (6.0, 1.0)])
    assert route.offsets[0] == RouteOffset(1.0, 0.5)


def test_route_needs_four_points():
    with pytest.raises(ValueError, match='at least 4'):
        MissionRoute([RouteOffset(1.0, 1.0)] * 3)


def test_offset_lists_must_match():
    with pytest.raises(ValueError, match='same length'):
        MissionRoute.from_offset_lists([1.0, 2.0], [1.0])


def test_waypoint_error_formula_8():
    assert waypoint_error((3.0, 4.0), (0.0, 0.0)) == 5.0


def test_arrival_requires_settle_time_inside_tolerance():
    monitor = WaypointArrivalMonitor(tolerance=0.2, settle_time=1.0)
    target = (0.0, 0.0)
    assert not monitor.update((0.5, 0.0), target, 0.0)
    assert not monitor.update((0.1, 0.0), target, 1.0)
    assert not monitor.update((0.1, 0.1), target, 1.5)
    assert monitor.update((0.0, 0.2), target, 2.0)      # boundary counts as inside
    assert not monitor.update((0.3, 0.0), target, 2.1)  # leaving resets the timer
    assert not monitor.update((0.0, 0.0), target, 2.2)
    monitor.reset()
    assert not monitor.update((0.0, 0.0), target, 5.0)
    assert monitor.update((0.0, 0.0), target, 6.0)


def test_zero_settle_time_reports_immediately():
    monitor = WaypointArrivalMonitor(tolerance=0.1, settle_time=0.0)
    assert monitor.is_inside((0.05, 0.0), (0.0, 0.0))
    assert monitor.update((0.05, 0.0), (0.0, 0.0), 3.0)


@pytest.mark.parametrize('tolerance, settle', [(0.0, 1.0), (0.2, -1.0)])
def test_invalid_monitor(tolerance, settle):
    with pytest.raises(ValueError):
        WaypointArrivalMonitor(tolerance, settle)


def test_sequencer_walks_through_targets():
    sequencer = WaypointSequencer([(1.0, 1.0), (2.0, 2.0)])
    assert sequencer.current_target == (1.0, 1.0) and not sequencer.is_finished
    sequencer.advance()
    assert sequencer.current_target == (2.0, 2.0) and sequencer.index == 1
    sequencer.advance()
    assert sequencer.is_finished and sequencer.current_target is None
    with pytest.raises(RuntimeError):
        sequencer.advance()


def test_sequencer_needs_targets():
    with pytest.raises(ValueError):
        WaypointSequencer([])
