import csv
import json
import os

import pytest

from uav_mission.core.frames import Pose3D
from uav_mission.core.mission_logbook import (
    EVENTS_FILE, METRICS_FILE, MissionLogbook, run_directory, RunWriter, TELEMETRY_COLUMNS,
    TELEMETRY_FILE)
from uav_mission.core.mission_messages import Event, PLAN_STATUS_PLANNED, PlanReport


def mission_event(kind, time, **data):
    return Event(kind, time, data)


def make_logbook():
    return MissionLogbook('t2_route', 0.0, {'waypoint.acceptance_tolerance': 0.2})


def test_run_directory():
    assert run_directory('experiments', 't2', '20260101_120000') == os.path.join(
        'experiments', 't2', '20260101_120000')


def test_full_run_report(tmp_path):
    logbook = make_logbook()
    logbook.on_state('waiting_for_system')
    assert not logbook.is_finished
    logbook.add_telemetry_row(0.5)  # nothing received yet
    logbook.on_odometry(Pose3D(8.4, 1.8, 0.2, 0.0))  # before the flight: not counted
    logbook.on_scan_min(0.3)
    logbook.on_event('mission', mission_event('mission_started', 10.0, start=[0.0, 0.0],
                                              targets=[[-1.0, 0.0], [-1.0, -1.0]]))
    logbook.on_plan_report(PlanReport(1, PLAN_STATUS_PLANNED, False, path_length_m=1.0,
                                      expanded_cells=12, planning_time_ms=3.0), 11.0)
    logbook.on_pose(Pose3D(0.0, 0.0, 2.2, 0.0))
    logbook.on_odometry(Pose3D(8.4, 1.8, 2.2, 0.0))
    logbook.on_odometry(Pose3D(7.4, 1.8, 2.2, 0.0))
    logbook.on_scan_min(1.2)
    logbook.on_command(0.5, 0.0, 0.1, 12.0)
    row = logbook.add_telemetry_row(12.0)
    assert row['target_x'] == -1.0 and row['target_distance'] == pytest.approx(1.0)
    assert row['cmd_vx'] == 0.5 and row['cmd_time'] == 12.0 and row['height'] == 2.2
    logbook.on_event('mission', mission_event('waypoint_reached', 20.0, index=1,
                                              target=[-1.0, 0.0], actual=[-0.9, 0.0],
                                              error=0.1))
    logbook.on_event('mission', mission_event('waypoint_reached', 30.0, index=2,
                                              target=[-1.0, -1.0], actual=[-1.0, -1.1],
                                              error=0.1))
    assert logbook.add_telemetry_row(31.0)['target_x'] is None
    logbook.on_event('safety', mission_event('critical_distance', 31.0, distance=0.4))
    logbook.on_event('safety', mission_event('mission_started', 31.0))  # wrong source
    logbook.on_event('mission', mission_event('ready_for_mission', 32.0))
    logbook.on_event('mission', mission_event('state_changed', 40.0, previous='landing',
                                              state='completed', reason='landed'))
    logbook.on_event('mission', mission_event('mission_finished', 40.0, success=True))
    logbook.on_state('completed')
    logbook.on_odometry(Pose3D(0.0, 0.0, 0.2, 0.0))  # after the flight: not counted
    assert logbook.is_finished

    report = logbook.build_report()
    metrics = report['metrics']
    assert report['final_state'] == 'completed' and report['final_reason'] == 'landed'
    assert report['ready_for_mission'] is True
    assert metrics['travelled_distance_m'] == pytest.approx(1.0)
    assert metrics['min_obstacle_distance_m'] == 1.2
    assert metrics['mission_duration_s'] == 30.0 and metrics['success'] is True
    assert metrics['waypoints_reached'] == 2 and metrics['planned_path_length_m'] == 1.0
    assert report['event_counts']['waypoint_reached'] == 2
    assert report['parameters'] == {'waypoint.acceptance_tolerance': 0.2}

    paths = RunWriter(str(tmp_path / 'run')).write(logbook)
    with open(paths[METRICS_FILE], encoding='utf-8') as stream:
        assert json.load(stream)['scenario'] == 't2_route'
    with open(paths[TELEMETRY_FILE], encoding='utf-8') as stream:
        rows = list(csv.DictReader(stream))
    assert len(rows) == 3 and tuple(rows[0]) == TELEMETRY_COLUMNS
    with open(paths[EVENTS_FILE], encoding='utf-8') as stream:
        journal = [json.loads(line) for line in stream]
    assert journal[1]['source'] == 'planner' and journal[1]['time'] == 11.0


def test_empty_report():
    report = make_logbook().build_report()
    assert report['final_state'] is None and report['targets'] == []


def test_paths_map_and_obstacles_are_written(tmp_path):
    from uav_mission.core.grid_map import GridMap
    from uav_mission.core.mission_logbook import MAP_IMAGE_FILE, MAP_METADATA_FILE, PATHS_FILE
    logbook = make_logbook()
    logbook.on_event('scenario', mission_event('obstacle_requested', 5.0, name='box',
                                               footprint_map=[[0.3, 0.3], [0.5, 0.5]]))
    logbook.on_event('scenario', mission_event('obstacle_requested', 5.0, name='no_tf',
                                               footprint_map=None))
    logbook.on_path([(0.0, 0.0), (1.0, 0.5)], 6.0)
    values = [0] * 100
    values[33] = 100
    logbook.on_map(GridMap(10, 10, 0.1, 0.0, 0.0, values, 65), 7.5)
    seen = [entry for entry in logbook.journal if entry['kind'] == 'obstacle_on_map']
    assert seen == [{'source': 'logger', 'kind': 'obstacle_on_map', 'time': 7.5,
                     'name': 'box', 'delay_s': 2.5}]
    paths = RunWriter(str(tmp_path)).write(logbook)
    assert set(paths) >= {PATHS_FILE, MAP_IMAGE_FILE, MAP_METADATA_FILE}
    with open(paths[PATHS_FILE], encoding='utf-8') as stream:
        assert json.load(stream) == [{'time': 6.0, 'points': [[0.0, 0.0], [1.0, 0.5]]}]
    with open(paths[METRICS_FILE], encoding='utf-8') as stream:
        assert json.load(stream)['obstacles'][0]['name'] == 'box'


def test_skipped_checkpoint_is_journaled_and_moves_the_target():
    logbook = make_logbook()
    logbook.on_event('mission', mission_event('mission_started', 10.0, start=[0.0, 0.0],
                                              targets=[[-1.0, 0.0], [-1.0, -1.0]]))
    logbook.on_event('mission', mission_event('waypoint_skipped', 20.0, index=1,
                                              target=[-1.0, 0.0], reason='blocked',
                                              blocked_for=5.0))
    logbook.on_pose(Pose3D(0.0, 0.0, 2.2, 0.0))
    assert logbook.add_telemetry_row(21.0)['target_y'] == -1.0
    report = logbook.build_report()
    assert report['metrics']['skipped_waypoints'] == [1]
    assert report['metrics']['waypoints_reached'] == 0
