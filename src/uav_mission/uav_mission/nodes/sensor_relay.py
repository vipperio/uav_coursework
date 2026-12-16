"""sensor_relay node: passes sensor topics to the mission and cuts them off on a trigger.

Used by the data loss scenarios (methodology 8.5, core.sensor_dropout); in the other
scenarios it has nothing to relay and only waits for the end of the mission.
"""

from typing import Dict, List

from rosidl_runtime_py.utilities import get_message
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String

from .node_support import HISTORY_QOS, MissionNode, RELIABLE_QOS, run_node
from ..core.mission_config import unflatten_parameters
from ..core.mission_messages import Event
from ..core.scenario_triggers import CHECKPOINT_DONE_EVENTS, leg_after_checkpoints
from ..core.sensor_dropout import dropout_specs_from_parameters, DropoutSwitch

OUTPUT_QUEUE_DEPTH = 10  # reliable output: compatible with reliable and best-effort readers


class SensorRelayNode(MissionNode):
    """One subscription and one publisher per relayed topic."""

    def __init__(self) -> None:
        super().__init__('sensor_relay')
        specs = dropout_specs_from_parameters(unflatten_parameters(self.flat_parameters))
        self.switches: List[DropoutSwitch] = [DropoutSwitch(spec) for spec in specs]
        self._reached = 0
        self._announced: Dict[str, bool] = {}
        self._event_publisher = self.create_publisher(String, self.topic('scenario_events'),
                                                      HISTORY_QOS)
        for switch in self.switches:
            message_type = get_message(switch.spec.message_type)
            publisher = self.create_publisher(message_type, switch.spec.output_topic,
                                              OUTPUT_QUEUE_DEPTH)
            self.create_subscription(message_type, switch.spec.input_topic,
                                     self._forwarder(switch, publisher),
                                     qos_profile_sensor_data)
        self.create_subscription(String, self.topic('mission_events'), self._on_mission_event,
                                 RELIABLE_QOS)
        self.subscribe_mission_state()
        self.create_timer(1.0 / self.config.rates.control, self._tick)

    def _forwarder(self, switch: DropoutSwitch, publisher):
        def forward(message) -> None:
            if switch.forwarding(self.now_seconds()):
                publisher.publish(message)
        return forward

    def _on_mission_event(self, message: String) -> None:
        event = Event.from_json(message.data)
        if event.kind in CHECKPOINT_DONE_EVENTS:
            self._reached = int(event.data['index'])

    def _tick(self) -> None:
        now = self.now_seconds()
        if now <= 0.0:
            return
        state = None if self.mission_state is None else self.mission_state.value
        leg = leg_after_checkpoints(self._reached, state)
        for switch in self.switches:
            switch.update(now, state, leg)
            forwarding = switch.forwarding(now)
            if self._announced.get(switch.spec.name, True) != forwarding:
                self._announced[switch.spec.name] = forwarding
                kind = 'sensor_restored' if forwarding else 'sensor_dropout'
                self.publish_event(self._event_publisher, Event(kind, now, {
                    'name': switch.spec.name, 'topic': switch.spec.output_topic}))
                self.get_logger().warning(f'{kind}: {switch.spec.output_topic}')
        self.finish_if_mission_over()


def main(args=None) -> None:
    """Entry point."""
    run_node(SensorRelayNode, args)
