import pytest

from uav_mission.core.sensor_dropout import (
    dropout_specs_from_parameters, DropoutSpec, DropoutSwitch)


def section(**overrides):
    values = {'names': ['scan'], 'input_topics': ['/scan'],
              'output_topics': ['/sensor_relay/scan'],
              'message_types': ['sensor_msgs/msg/LaserScan'], 'trigger': ['following'],
              'trigger_leg': [2], 'trigger_delay': [1.0], 'duration': [0.0]}
    values.update(overrides)
    return {'sensor_dropout': values}


def test_specs_from_parameters():
    assert dropout_specs_from_parameters({}) == ()
    spec, = dropout_specs_from_parameters(section())
    assert spec.output_topic == '/sensor_relay/scan' and spec.trigger_leg == 2


@pytest.mark.parametrize('overrides', [{'duration': []}, {'output_topics': ['/scan']},
                                       {'message_types': ['LaserScan']},
                                       {'duration': [-1.0]}, {'names': ['']},
                                       {'trigger': ['never']}])
def test_invalid_specs(overrides):
    with pytest.raises(ValueError):
        dropout_specs_from_parameters(section(**overrides))


def test_permanent_dropout():
    switch = DropoutSwitch(dropout_specs_from_parameters(section())[0])
    switch.update(1.0, 'following_path', 1)
    assert switch.forwarding(1.0)
    switch.update(2.0, 'following_path', 2)
    switch.update(3.0, 'following_path', 2)
    assert switch.started_at == 3.0 and not switch.forwarding(1000.0)


def test_temporary_dropout():
    spec = DropoutSpec('odometry', '/odometry', '/relay/odometry', 'nav_msgs/msg/Odometry',
                       'start', 1, 0.0, duration=2.0)
    switch = DropoutSwitch(spec)
    switch.update(5.0, None, 1)
    assert not switch.forwarding(6.0)
    assert switch.forwarding(7.0)
