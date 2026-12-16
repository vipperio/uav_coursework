import pytest

from uav_mission.core.frames import Transform2D
from uav_mission.core.grid_map import GridMap
from uav_mission.core.scenario_obstacles import (
    box_corners, box_sdf, create_command, creation_succeeded, distance_to_box,
    footprint_in_map, ObstacleMapTracker, ObstacleSchedule, ObstacleSettings, ObstacleSpec,
    obstacle_settings_from_parameters, occupied_fraction, placement_warnings)


def section(**overrides):
    values = {'names': ['a', 'b'], 'x': [1.0, -0.5], 'y': [2.0, 0.0], 'size_x': [0.4, 0.2],
              'size_y': [0.4, 0.2], 'height': [4.0, 4.0], 'trigger': ['start', 'following'],
              'trigger_leg': [1, 2], 'trigger_delay': [0.0, 1.0],
              'relative_to_drone': [False, True]}
    values.update(overrides)
    return {'obstacles': values}


def test_settings_from_parameters():
    assert obstacle_settings_from_parameters({}).obstacles == ()
    settings = obstacle_settings_from_parameters(section(body_clearance=0.4, world_name='w'))
    assert [spec.name for spec in settings.obstacles] == ['a', 'b']
    assert settings.obstacles[1].relative_to_drone and settings.obstacles[1].trigger_leg == 2
    assert settings.body_clearance == 0.4 and settings.world_name == 'w'


@pytest.mark.parametrize('overrides', [{'x': [1.0]}, {'names': ['a', 'a']},
                                       {'body_clearance': -1.0}, {'size_x': [0.0, 0.2]},
                                       {'trigger': ['start', 'never']}])
def test_invalid_settings(overrides):
    with pytest.raises(ValueError):
        obstacle_settings_from_parameters(section(**overrides))


def test_invalid_spec_name():
    with pytest.raises(ValueError):
        ObstacleSpec('', 0.0, 0.0, 1.0, 1.0, 1.0)


def test_distance_to_box():
    assert distance_to_box((0.0, 0.0), (0.0, 0.0), 1.0, 1.0) == 0.0
    assert distance_to_box((2.0, 0.0), (0.0, 0.0), 1.0, 1.0) == pytest.approx(1.5)
    assert distance_to_box((1.5, 1.5), (0.0, 0.0), 1.0, 1.0) == pytest.approx(2 ** 0.5)


def test_schedule_triggers_relative_placement_and_postponing():
    schedule = ObstacleSchedule(obstacle_settings_from_parameters(section()))
    orders = schedule.update(1.0, None, 1, None)
    assert [(o.spec.name, o.centre) for o in orders] == [('a', (1.0, 2.0))]
    assert schedule.pending == ['b']
    assert schedule.update(2.0, 'following_path', 2, None) == []  # delay not over
    assert schedule.update(3.0, 'following_path', 2, None) == []  # relative: no drone pose
    # box 0.5 m west of the drone: clearance 0.4 >= 0.3, created
    orders = schedule.update(3.1, 'following_path', 2, (5.0, 1.0))
    assert orders[0].centre == (4.5, 1.0) and schedule.pending == []
    assert schedule.update(4.0, 'following_path', 2, (5.0, 1.0)) == []


def test_schedule_waits_while_the_drone_is_on_the_spot():
    settings = ObstacleSettings((ObstacleSpec('a', 0.0, 0.0, 0.4, 0.4, 4.0),), 0.3)
    schedule = ObstacleSchedule(settings)
    assert schedule.update(1.0, None, 1, (0.3, 0.0)) == []
    assert schedule.postponed == {'a': pytest.approx(0.1)}
    assert len(schedule.update(2.0, None, 1, (1.0, 0.0))) == 1


def test_placement_warnings():
    spec = ObstacleSpec('a', 0.0, 0.0, 0.4, 0.4, 4.0)
    assert placement_warnings((0.0, 0.0), spec, None, [(5.0, 5.0)], 0.7) == []
    assert placement_warnings((0.0, 0.0), spec, (3.0, 0.0), [], 0.7) == []
    warnings = placement_warnings((0.0, 0.0), spec, (0.5, 0.0), [(5.0, 5.0), (0.0, 0.6)], 0.7)
    assert len(warnings) == 2
    assert 'drone' in warnings[0] and 'checkpoint 2' in warnings[1]
    warnings = placement_warnings((0.0, 0.0), spec, None, [(0.0, 0.85), (0.0, 0.95)], 0.8, 0.7)
    assert 'skipped' in warnings[0] and 'nearest free cell' in warnings[1]


def test_gazebo_request():
    sdf = box_sdf('box', (1.0, 2.0), 0.4, 0.5, 4.0)
    assert "<model name='box'>" in sdf and '<pose>1.0 2.0 2.0 0 0 0</pose>' in sdf
    assert '<size>0.4 0.5 4.0</size>' in sdf
    command = create_command('maze', sdf, 5000)
    assert command[:4] == ['gz', 'service', '-s', '/world/maze/create']
    assert command[-1] == f'sdf: "{sdf}"'
    assert creation_succeeded(0, 'data: true')
    assert not creation_succeeded(0, 'data: false') and not creation_succeeded(1, 'data: true')


def small_map(occupied_cells=()):
    values = [0] * 100
    for row, column in occupied_cells:
        values[row * 10 + column] = 100
    return GridMap(10, 10, 0.1, 0.0, 0.0, values, 65)


def test_footprint_and_occupancy():
    assert box_corners((1.0, 1.0), 0.4, 0.2) == ((0.8, 0.9), (1.2, 1.1))
    footprint = footprint_in_map((5.4, 5.4), (0.2, 0.2), Transform2D(-5.0, -5.0, 0.0))
    assert footprint[0] == pytest.approx((0.3, 0.3)) and footprint[1] == pytest.approx(
        (0.5, 0.5))
    # cell centres 0.35 and 0.45 fall inside: 4 cells, 1 occupied
    assert occupied_fraction(small_map([(3, 3)]), footprint) == pytest.approx(0.25)
    assert occupied_fraction(small_map(), ((5.0, 5.0), (6.0, 6.0))) == 0.0  # outside
    assert occupied_fraction(small_map(), ((0.31, 0.31), (0.34, 0.34))) == 0.0  # no centre


def test_map_tracker_reports_the_first_appearance():
    tracker = ObstacleMapTracker()
    tracker.add('a', 10.0, ((0.3, 0.3), (0.5, 0.5)))
    assert tracker.on_map(small_map(), 11.0) == []
    first = tracker.on_map(small_map([(3, 3), (4, 4)]), 12.0)
    assert [obstacle.name for obstacle in first] == ['a']
    assert tracker.on_map(small_map([(3, 3)]), 13.0) == []
    report = tracker.obstacles[0].to_dict()
    assert report['map_delay_s'] == 2.0 and report['max_occupied_fraction'] == 0.5
    tracker.add('b', 20.0, ((0.0, 0.0), (0.1, 0.1)))
    assert tracker.obstacles[1].to_dict()['map_delay_s'] is None
