import numpy as np

from uav_mission.core.demo_view import (
    FREE_VALUE, MARGIN_VALUE, PathHistory, Trajectory, margin_layer, mission_targets,
    obstacle_footprint)
from uav_mission.core.mission_messages import Event

from conftest import map_from_ascii
from core.test_planning_pipeline import make_pipeline

ROOM = '''
    .......
    .......
    ...#...
    .......
    .......
'''


def layer_rows(values, grid_map):
    """Rows of the flat layer, top row first (as in the ASCII picture)."""
    return values.reshape(grid_map.height, grid_map.width)[::-1]


def test_margin_layer_marks_obstacle_and_zone_around_it():
    grid_map = map_from_ascii(ROOM)
    values = margin_layer(make_pipeline(margin=1.0), grid_map, [])
    assert values.dtype == np.int8 and values.shape == (35,)
    rows = layer_rows(values, grid_map)
    assert rows[2, 3] == MARGIN_VALUE and rows[2, 2] == MARGIN_VALUE
    assert rows[1, 3] == MARGIN_VALUE and rows[0, 0] == FREE_VALUE
    assert rows[2, 0] == FREE_VALUE


def test_margin_layer_includes_fresh_scan_returns_like_the_planner():
    grid_map = map_from_ascii(ROOM)
    with_scan = layer_rows(margin_layer(make_pipeline(), grid_map, [(0.5, 0.5)]), grid_map)
    assert with_scan[4, 0] == MARGIN_VALUE
    without_overlay = margin_layer(make_pipeline(overlay=False), grid_map, [(0.5, 0.5)])
    assert layer_rows(without_overlay, grid_map)[4, 0] == FREE_VALUE


def test_path_history_marks_replans_by_the_same_goal():
    history = PathHistory()
    assert history.add([]) is None
    assert history.add([(0.0, 0.0), (2.0, 0.0)]) is False
    assert history.add([(1.0, 1.0), (2.1, 0.0)]) is True
    assert history.add([(2.0, 0.0), (4.0, 0.0)]) is False
    assert [is_replan for _, is_replan in history.paths] == [False, True, False]
    history.clear()
    assert history.paths == []


def test_trajectory_skips_jitter():
    track = Trajectory(0.05)
    assert track.add((0.0, 0.0))
    assert not track.add((0.01, 0.0))
    assert track.add((0.1, 0.0))
    assert track.points == [(0.0, 0.0), (0.1, 0.0)]
    track.clear()
    assert track.points == []


def test_targets_and_obstacle_from_events():
    started = Event('mission_started', 1.0, {'targets': [[1, 2], [3, 4]]})
    assert mission_targets(started) == ((1.0, 2.0), (3.0, 4.0))
    assert mission_targets(Event('mission_started', 1.0)) is None
    assert mission_targets(Event('planned', 1.0, {'targets': []})) is None
    requested = Event('obstacle_requested', 2.0,
                      {'name': 'box', 'footprint_map': [[0, 0], [0.5, 0.5]]})
    assert obstacle_footprint(requested) == ('box', (0.0, 0.0), (0.5, 0.5))
    unnamed = Event('obstacle_requested', 2.0, {'footprint_map': [[0, 0], [1, 1]]})
    assert obstacle_footprint(unnamed)[0] == 'obstacle'
    assert obstacle_footprint(Event('obstacle_requested', 2.0, {'footprint_map': None})) is None
    assert obstacle_footprint(Event('obstacle_created', 2.0)) is None
