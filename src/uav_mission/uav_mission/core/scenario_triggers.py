"""When a scenario event (an obstacle, a sensor dropout) happens, in mission terms.

  start      at once (before takeoff)
  following  `delay` s after the drone started following the path of leg `leg`
  holding    `delay` s after the drone arrived at checkpoint `leg` (hover)
"""

from dataclasses import dataclass, field
from typing import Optional

TRIGGER_START = 'start'
TRIGGER_FOLLOWING = 'following'
TRIGGER_HOLDING = 'holding'
TRIGGERS = (TRIGGER_START, TRIGGER_FOLLOWING, TRIGGER_HOLDING)
STATE_FOR_TRIGGER = {TRIGGER_FOLLOWING: 'following_path', TRIGGER_HOLDING: 'holding_at_waypoint'}
# Mission events that close a leg: the checkpoint was reached or skipped (data: index).
CHECKPOINT_DONE_EVENTS = ('waypoint_reached', 'waypoint_skipped')


def leg_after_checkpoints(reached: int, state: Optional[str]) -> int:
    """Number of the current leg from the checkpoints reached so far.

    While holding at checkpoint k the leg is still k (the trigger `holding` names the
    checkpoint); afterwards the next leg k + 1 begins."""
    return reached if state == STATE_FOR_TRIGGER[TRIGGER_HOLDING] else reached + 1


@dataclass
class ScenarioTrigger:
    """Fires once: when its condition has held for `delay` seconds (it need not keep
    holding afterwards, so a short hover still counts once the delay has started)."""

    kind: str = TRIGGER_START
    leg: int = 1
    delay: float = 0.0
    armed_at: Optional[float] = field(default=None, init=False)

    def __post_init__(self) -> None:
        if self.kind not in TRIGGERS:
            raise ValueError(f'trigger must be one of {TRIGGERS}, got {self.kind!r}')
        if self.leg < 1 or self.delay < 0.0:
            raise ValueError('trigger leg must be >= 1 and delay >= 0')

    def condition(self, state: Optional[str], leg: int) -> bool:
        """True while the mission is where the trigger points."""
        if self.kind == TRIGGER_START:
            return True
        return state == STATE_FOR_TRIGGER[self.kind] and leg == self.leg

    def update(self, now: float, state: Optional[str], leg: int) -> bool:
        """True once the delay has passed since the condition first held."""
        if self.armed_at is None:
            if not self.condition(state, leg):
                return False
            self.armed_at = now
        return now - self.armed_at >= self.delay
