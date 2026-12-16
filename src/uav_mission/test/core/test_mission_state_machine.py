import pytest

from uav_mission.core.mission_state_machine import (
    AIRBORNE_STATES, InvalidTransitionError, MissionState, MissionStateMachine,
    TERMINAL_STATES, allowed_transitions)

S = MissionState


class ManualClock:
    def __init__(self):
        self.now = 0.0

    def __call__(self):
        return self.now


NOMINAL_MISSION = [
    S.PREARM_CHECK, S.SETTING_GUIDED, S.ARMING, S.TAKING_OFF, S.PLANNING, S.FOLLOWING_PATH,
    S.WAITING_FOR_REPLAN, S.PLANNING, S.FOLLOWING_PATH, S.HOLDING_AT_WAYPOINT, S.PLANNING,
    S.FOLLOWING_PATH, S.HOLDING_AT_WAYPOINT, S.LANDING, S.WAITING_FOR_LANDING, S.COMPLETED]


def test_nominal_mission_with_one_replan_is_accepted():
    clock = ManualClock()
    machine = MissionStateMachine(clock)
    for step, state in enumerate(NOMINAL_MISSION, start=1):
        clock.now = float(step)
        record = machine.transition_to(state, f'step {step}')
        assert record.current is state and record.timestamp == float(step)
    assert machine.is_terminal and machine.state is S.COMPLETED
    assert len(machine.history) == len(NOMINAL_MISSION)
    assert machine.history[0].previous is S.WAITING_FOR_SYSTEM


def test_invalid_transition_is_rejected_and_state_kept():
    machine = MissionStateMachine(ManualClock())
    with pytest.raises(InvalidTransitionError, match='WAITING_FOR_SYSTEM -> LANDING'):
        machine.transition_to(S.LANDING, 'skip everything')
    assert machine.state is S.WAITING_FOR_SYSTEM and machine.history == []


def test_failsafe_from_every_airborne_state():
    for state in AIRBORNE_STATES | {S.WAITING_FOR_LANDING}:
        assert S.FAILSAFE_LANDING in allowed_transitions(state)
        assert S.FAILED not in allowed_transitions(state)
    machine = MissionStateMachine(ManualClock(), initial=S.FOLLOWING_PATH)
    assert machine.is_airborne
    machine.transition_to(S.FAILSAFE_LANDING, 'odometry lost')
    machine.transition_to(S.FAILED, 'landed after failsafe')
    assert machine.is_terminal


def test_ground_states_fail_directly_and_terminal_states_are_final():
    for state in (S.WAITING_FOR_SYSTEM, S.PREARM_CHECK, S.SETTING_GUIDED, S.ARMING):
        assert S.FAILED in allowed_transitions(state)
        assert S.FAILSAFE_LANDING not in allowed_transitions(state)
    for state in TERMINAL_STATES:
        assert allowed_transitions(state) == frozenset()


def test_time_in_state():
    clock = ManualClock()
    machine = MissionStateMachine(clock)
    clock.now = 2.5
    assert machine.time_in_state() == 2.5
    machine.transition_to(S.PREARM_CHECK, 'system ready')
    clock.now = 3.0
    assert machine.time_in_state() == 0.5
    assert not machine.is_airborne and machine.can_transition(S.SETTING_GUIDED)
