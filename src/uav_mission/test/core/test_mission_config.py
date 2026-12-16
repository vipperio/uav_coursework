import copy
import os

import pytest
import yaml

from uav_mission.core.mission_config import (
    ExperimentPlan, apply_overrides, extract_ros_parameters, flatten_parameters,
    load_mission_config, mission_config_from_parameters, unflatten_parameters)
from uav_mission.core.path_smoothing import SmoothingMode
from uav_mission.core.planners.planner_factory import create_planner


def read_yaml(config_dir, name):
    with open(os.path.join(config_dir, name), encoding='utf-8') as stream:
        return yaml.safe_load(stream)


@pytest.fixture
def parameters(config_dir):
    return extract_ros_parameters(read_yaml(config_dir, 'mission.yaml'))


def test_repository_mission_config_is_valid_and_builds_a_planner(config_dir):
    config = load_mission_config(os.path.join(config_dir, 'mission.yaml'))
    assert len(config.route.offsets) >= 4
    assert isinstance(config.smoothing.mode, SmoothingMode)
    assert config.following.max_speed > 0.0 and config.map.safety_margin > 0.0
    assert {'takeoff', 'leg', 'mission', 'replan'} <= set(config.timeouts)
    assert {'odometry', 'scan', 'map'} <= set(config.data_freshness)
    create_planner(config.planner)


def test_repository_experiment_plan_is_valid(config_dir, parameters):
    plan = ExperimentPlan.from_dict(read_yaml(config_dir, 'experiments.yaml'))
    overrides = plan.parameter_overrides()
    assert len(overrides) == len(plan.values) * plan.repetitions
    flat = flatten_parameters(parameters)
    assert plan.studied_parameter in flat
    assert flat[plan.studied_parameter] == pytest.approx(plan.base_value)
    for override in overrides:
        config = mission_config_from_parameters(apply_overrides(parameters, override))
        assert config.waypoint.acceptance_tolerance in plan.values


@pytest.mark.parametrize('path, value, message', [
    (('map', 'safety_margin'), 0.2, 'safety_margin'),
    (('path_following', 'max_speed'), 1.5, 'max_speed'),
    (('path_following', 'max_speed'), 0.2, 'max_speed'),
    (('waypoint', 'acceptance_tolerance'), 0.0, 'acceptance_tolerance'),
    (('obstacle_detection', 'critical_distance'), -1.0, 'critical_distance'),
    (('flight', 'takeoff_altitude'), 0.0, 'takeoff_altitude'),
    (('timeouts', 'leg'), 0.0, 'leg'),
    (('smoothing', 'mode'), 'twice', 'twice'),
])
def test_invalid_values_are_rejected(parameters, path, value, message):
    broken = copy.deepcopy(dict(parameters))
    broken[path[0]] = dict(broken[path[0]])
    broken[path[0]][path[1]] = value
    with pytest.raises(ValueError, match=message):
        mission_config_from_parameters(broken)


def test_missing_section_is_reported(parameters):
    broken = dict(parameters)
    del broken['planner']
    with pytest.raises(ValueError, match='planner'):
        mission_config_from_parameters(broken)


def test_extract_ros_parameters():
    assert extract_ros_parameters({'node': {'ros__parameters': {'a': 1}}}) == {'a': 1}
    with pytest.raises(ValueError):
        extract_ros_parameters({'comment': 'text', 'node': {'other': 1}})


def test_flatten_and_unflatten_round_trip():
    nested = {'a': {'b': 1, 'c': {'d': [1, 2]}}, 'e': 'x'}
    flat = flatten_parameters(nested)
    assert flat == {'a.b': 1, 'a.c.d': [1, 2], 'e': 'x'}
    assert unflatten_parameters(flat) == nested


def test_apply_overrides_rejects_unknown_names():
    with pytest.raises(KeyError):
        apply_overrides({'a': {'b': 1}}, {'a.z': 2})
    assert apply_overrides({'a': {'b': 1}}, {'a.b': 2}) == {'a': {'b': 2}}


@pytest.mark.parametrize('document, message', [
    ({'studied_parameter': 'p', 'base_value': 1, 'values': [1, 2], 'repetitions': 1},
     'At least 3'),
    ({'studied_parameter': 'p', 'base_value': 9, 'values': [1, 2, 3], 'repetitions': 1},
     'base value'),
    ({'studied_parameter': 'p', 'base_value': 1, 'values': [1, 2, 3], 'repetitions': 0},
     'repetitions'),
])
def test_invalid_experiment_plans(document, message):
    with pytest.raises(ValueError, match=message):
        ExperimentPlan.from_dict(document)


def test_node_sections_are_loaded(config_dir):
    config = load_mission_config(os.path.join(config_dir, 'mission.yaml'))
    assert config.scenario.fly_mission
    assert config.map.planning_inflation == pytest.approx(
        config.map.safety_margin + config.map.tracking_error_allowance)
    assert config.service_calls.prearm.max_attempts >= config.service_calls.default.max_attempts
    assert config.flight.takeoff_altitude == config.takeoff_altitude
    assert config.topics['velocity_command'].startswith('/')
    assert set(config.services) == {'prearm_check', 'mode_switch', 'arm_motors', 'takeoff'}
    assert config.frames.map and config.rates.control > 0.0
    assert config.logging.output_root and config.metrics.min_travel_step >= 0.0
    assert config.replanning.path_check_period > 0.0
    assert 0.0 < config.goal_search_radius <= config.map.tracking_error_allowance
    assert 0.0 < config.replanning.skip_blocked_waypoint_after < config.timeouts['replan']


def test_offline_configuration_without_node_sections(parameters):
    minimal = {key: value for key, value in parameters.items()
               if key in ('route', 'planner', 'map', 'smoothing', 'path_following',
                          'waypoint', 'obstacle_detection', 'flight', 'timeouts',
                          'data_freshness')}
    config = mission_config_from_parameters(minimal)
    assert config.topics == {} and config.flight is None


@pytest.mark.parametrize('section, key, value, message', [
    ('topics', 'scan', '', 'topics: scan'),
    ('flight', 'takeoff_reached_ratio', 1.5, 'takeoff_reached_ratio'),
    ('map', 'tracking_error_allowance', -0.1, 'tracking_error_allowance'),
    ('rates', 'control', 0.0, 'control'),
    ('flight', 'min_flight_height', 2.0, 'min_flight_height'),
    ('planner', 'goal_search_radius', 0.5, 'goal_search_radius'),
    ('replanning', 'skip_blocked_waypoint_after', 100.0, 'skip_blocked_waypoint_after'),
])
def test_invalid_node_values_are_rejected(parameters, section, key, value, message):
    broken = copy.deepcopy(dict(parameters))
    broken[section][key] = value
    with pytest.raises(ValueError, match=message):
        mission_config_from_parameters(broken)


def test_missing_timeout_is_reported(parameters):
    broken = copy.deepcopy(dict(parameters))
    del broken['timeouts']['landing']
    with pytest.raises(ValueError, match='landing'):
        mission_config_from_parameters(broken)


def test_node_output_topics_parsing_and_missing_nodes():
    from uav_mission.core.mission_config import missing_nodes, parse_node_topics
    topics = parse_node_topics(['planner=/planner/reports', ' logger = /run '])
    assert topics == {'planner': '/planner/reports', 'logger': '/run'}
    for bad in ('planner', '=/x', 'planner='):
        with pytest.raises(ValueError):
            parse_node_topics([bad])
    published = {'/planner/reports'}
    assert missing_nodes(('planner', 'logger', 'slam'), {'slam'}, published.__contains__,
                         topics) == ['logger']
