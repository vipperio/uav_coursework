"""Mission states and the allowed transitions between them."""

from dataclasses import dataclass
from enum import Enum
from typing import Callable, Dict, FrozenSet, List


class MissionState(Enum):
    """Mission life cycle, from waiting for ArduPilot to a terminal state."""

    WAITING_FOR_SYSTEM = 'waiting_for_system'
    PREARM_CHECK = 'prearm_check'
    SETTING_GUIDED = 'setting_guided'
    ARMING = 'arming'
    TAKING_OFF = 'taking_off'
    PLANNING = 'planning'
    FOLLOWING_PATH = 'following_path'
    HOLDING_AT_WAYPOINT = 'holding_at_waypoint'
    WAITING_FOR_REPLAN = 'waiting_for_replan'
    LANDING = 'landing'
    WAITING_FOR_LANDING = 'waiting_for_landing'
    FAILSAFE_LANDING = 'failsafe_landing'
    COMPLETED = 'completed'
    FAILED = 'failed'


S = MissionState
AIRBORNE_STATES: FrozenSet[MissionState] = frozenset({
    S.TAKING_OFF, S.PLANNING, S.FOLLOWING_PATH, S.HOLDING_AT_WAYPOINT,
    S.WAITING_FOR_REPLAN, S.LANDING})
TERMINAL_STATES: FrozenSet[MissionState] = frozenset({S.COMPLETED, S.FAILED})

_NORMAL_FLOW: Dict[MissionState, FrozenSet[MissionState]] = {
    S.WAITING_FOR_SYSTEM: frozenset({S.PREARM_CHECK}),
    # COMPLETED directly after the check: readiness-only scenario (T1).
    S.PREARM_CHECK: frozenset({S.SETTING_GUIDED, S.COMPLETED}),
    S.SETTING_GUIDED: frozenset({S.ARMING}),
    S.ARMING: frozenset({S.TAKING_OFF}),
    S.TAKING_OFF: frozenset({S.PLANNING}),
    S.PLANNING: frozenset({S.FOLLOWING_PATH, S.WAITING_FOR_REPLAN}),
    S.FOLLOWING_PATH: frozenset({S.HOLDING_AT_WAYPOINT, S.WAITING_FOR_REPLAN}),
    S.HOLDING_AT_WAYPOINT: frozenset({S.PLANNING, S.LANDING}),
    # LANDING: the last checkpoint was skipped (it stayed in an obstacle's safety zone).
    S.WAITING_FOR_REPLAN: frozenset({S.PLANNING, S.LANDING}),
    S.LANDING: frozenset({S.WAITING_FOR_LANDING}),
    S.WAITING_FOR_LANDING: frozenset({S.COMPLETED}),
    S.FAILSAFE_LANDING: frozenset({S.FAILED}),
    S.COMPLETED: frozenset(),
    S.FAILED: frozenset(),
}


def allowed_transitions(state: MissionState) -> FrozenSet[MissionState]:
    """Normal successors plus the safe exits: airborne -> failsafe landing, ground -> failed."""
    successors = set(_NORMAL_FLOW[state])
    if state in AIRBORNE_STATES or state is S.WAITING_FOR_LANDING:
        successors.add(S.FAILSAFE_LANDING)
    elif state not in TERMINAL_STATES:
        successors.add(S.FAILED)
    return frozenset(successors)


class InvalidTransitionError(RuntimeError):
    """Raised on a transition that is not in the table."""


@dataclass(frozen=True)
class TransitionRecord:
    """Logged state change (FR-13)."""

    previous: MissionState
    current: MissionState
    reason: str
    timestamp: float


class MissionStateMachine:
    """Holds the current state, validates transitions and keeps their history."""

    def __init__(self, clock: Callable[[], float],
                 initial: MissionState = MissionState.WAITING_FOR_SYSTEM) -> None:
        self._clock = clock
        self.state = initial
        self.entered_at = clock()
        self.history: List[TransitionRecord] = []

    @property
    def is_terminal(self) -> bool:
        """True in COMPLETED or FAILED."""
        return self.state in TERMINAL_STATES

    @property
    def is_airborne(self) -> bool:
        """True in states where the drone may be in the air."""
        return self.state in AIRBORNE_STATES

    def can_transition(self, target: MissionState) -> bool:
        """True if target is reachable from the current state."""
        return target in allowed_transitions(self.state)

    def transition_to(self, target: MissionState, reason: str) -> TransitionRecord:
        """Change state or raise InvalidTransitionError."""
        if not self.can_transition(target):
            raise InvalidTransitionError(
                f'Transition {self.state.name} -> {target.name} is not allowed')
        now = self._clock()
        record = TransitionRecord(self.state, target, reason, now)
        self.history.append(record)
        self.state = target
        self.entered_at = now
        return record

    def time_in_state(self) -> float:
        """Seconds spent in the current state."""
        return self._clock() - self.entered_at
