import pytest

from uav_mission.core.scenario_triggers import leg_after_checkpoints, ScenarioTrigger


def test_start_trigger_fires_after_its_delay():
    trigger = ScenarioTrigger('start', delay=2.0)
    assert not trigger.update(1.0, None, 1)
    assert trigger.update(3.0, 'waiting_for_system', 1)


def test_following_trigger_needs_state_and_leg_and_latches():
    trigger = ScenarioTrigger('following', leg=2, delay=1.0)
    assert not trigger.update(1.0, 'following_path', 1)
    assert not trigger.update(2.0, 'planning', 2)
    assert not trigger.update(3.0, 'following_path', 2)
    assert not trigger.update(3.5, 'waiting_for_replan', 2)  # delay already counting
    assert trigger.update(4.0, 'waiting_for_replan', 2)


def test_holding_trigger_and_leg_numbers():
    assert leg_after_checkpoints(0, 'following_path') == 1
    assert leg_after_checkpoints(1, 'holding_at_waypoint') == 1
    assert leg_after_checkpoints(1, 'planning') == 2
    trigger = ScenarioTrigger('holding', leg=1)
    assert trigger.update(5.0, 'holding_at_waypoint', 1)


@pytest.mark.parametrize('kind, leg, delay', [('sometimes', 1, 0.0), ('start', 0, 0.0),
                                              ('start', 1, -1.0)])
def test_invalid_triggers(kind, leg, delay):
    with pytest.raises(ValueError):
        ScenarioTrigger(kind, leg, delay)
