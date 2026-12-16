"""Sensor data loss in flight (emergency scenarios, methodology 8.5).

The real sensor topics cannot be switched off without touching the simulator, so a
scenario points the mission nodes at a relayed copy (e.g. `topics.scan: /sensor_relay/scan`)
and the relay stops forwarding when its trigger fires. SLAM keeps the original topic: the
loss is seen by the mission (planner, follower, safety monitor, logger), which is what the
error handling has to cope with.

Section `sensor_dropout` of a scenario, parallel arrays:
  names, input_topics, output_topics, message_types (e.g. sensor_msgs/msg/LaserScan),
  trigger, trigger_leg, trigger_delay (core.scenario_triggers), duration (s, 0 = until the end)
"""

from dataclasses import dataclass
from typing import Any, Mapping, Optional, Tuple

from .scenario_triggers import ScenarioTrigger

DROPOUT_ARRAYS = ('names', 'input_topics', 'output_topics', 'message_types', 'trigger',
                  'trigger_leg', 'trigger_delay', 'duration')


@dataclass(frozen=True)
class DropoutSpec:
    """One relayed topic and when it goes silent."""

    name: str
    input_topic: str
    output_topic: str
    message_type: str
    trigger: str
    trigger_leg: int
    trigger_delay: float
    duration: float = 0.0

    def __post_init__(self) -> None:
        if not self.name or not self.input_topic or not self.output_topic:
            raise ValueError('dropout name and topics must not be empty')
        if self.input_topic == self.output_topic:
            raise ValueError(f'dropout {self.name}: output topic must differ from the input')
        if self.message_type.count('/') != 2:
            raise ValueError(f'dropout {self.name}: message type must look like '
                             f'package/msg/Type, got {self.message_type!r}')
        if self.duration < 0.0:
            raise ValueError(f'dropout {self.name}: duration must be >= 0')
        self.make_trigger()

    def make_trigger(self) -> ScenarioTrigger:
        """A fresh trigger for this dropout."""
        return ScenarioTrigger(self.trigger, self.trigger_leg, self.trigger_delay)


def dropout_specs_from_parameters(parameters: Mapping[str, Any]) -> Tuple[DropoutSpec, ...]:
    """Read the optional `sensor_dropout` section; no section means no relays."""
    section = parameters.get('sensor_dropout')
    if not section:
        return ()
    names = list(section.get('names', []))
    columns = {key: list(section.get(key, [])) for key in DROPOUT_ARRAYS}
    for key, values in columns.items():
        if len(values) != len(names):
            raise ValueError(f'sensor_dropout.{key} must have {len(names)} values, '
                             f'got {len(values)}')
    return tuple(
        DropoutSpec(str(names[i]), str(columns['input_topics'][i]),
                    str(columns['output_topics'][i]), str(columns['message_types'][i]),
                    str(columns['trigger'][i]), int(columns['trigger_leg'][i]),
                    float(columns['trigger_delay'][i]), float(columns['duration'][i]))
        for i in range(len(names)))


class DropoutSwitch:
    """Forward or drop the messages of one relay."""

    def __init__(self, spec: DropoutSpec) -> None:
        self.spec = spec
        self._trigger = spec.make_trigger()
        self.started_at: Optional[float] = None

    def update(self, now: float, state: Optional[str], leg: int) -> None:
        """Advance the trigger with the mission progress."""
        if self.started_at is None and self._trigger.update(now, state, leg):
            self.started_at = now

    def forwarding(self, now: float) -> bool:
        """True while messages must be passed on."""
        if self.started_at is None:
            return True
        return self.spec.duration > 0.0 and now >= self.started_at + self.spec.duration
