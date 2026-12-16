"""mission_manager node: ArduPilot services, mission states, checkpoints (table 1).

All decisions are made by core.mission_controller.MissionController; this node converts
messages, calls services asynchronously and publishes the state, goals and events.
"""

from typing import Dict, List, Optional, Tuple

from ardupilot_msgs.msg import Status
from ardupilot_msgs.srv import ArmMotors, ModeSwitch, Takeoff
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String
from std_srvs.srv import Trigger

from .node_support import LATCHED_QOS, MissionNode, RELIABLE_QOS, run_node
from ..core.frames import Point2D
from ..core.mission_controller import (
    ARM, GUIDED, interpret_service_response, LAND, MissionController,
    NANOSECONDS_PER_SECOND, Observation, PREARM, ServiceRequest, TAKEOFF, VehicleStatus)
from ..core.mission_config import missing_nodes
from ..core.mission_messages import Event, PlanReport
from ..core.mission_state_machine import MissionState


class MissionManagerNode(MissionNode):
    """Implements the MissionPort of the controller with ROS 2 interfaces."""

    def __init__(self) -> None:
        super().__init__('mission_manager')
        services = self.config.services
        self._service_clients = {
            PREARM: self.create_client(Trigger, services['prearm_check']),
            GUIDED: self.create_client(ModeSwitch, services['mode_switch']),
            LAND: self.create_client(ModeSwitch, services['mode_switch']),
            ARM: self.create_client(ArmMotors, services['arm_motors']),
            TAKEOFF: self.create_client(Takeoff, services['takeoff']),
        }
        self._request_builders = {
            PREARM: lambda argument: Trigger.Request(),
            GUIDED: lambda argument: ModeSwitch.Request(mode=argument),
            LAND: lambda argument: ModeSwitch.Request(mode=argument),
            ARM: lambda argument: ArmMotors.Request(arm=argument),
            TAKEOFF: lambda argument: Takeoff.Request(alt=float(argument)),
        }
        self._state_publisher = self.create_publisher(String, self.topic('mission_state'),
                                                      LATCHED_QOS)
        self._goal_publisher = self.create_publisher(PoseStamped, self.topic('mission_goal'),
                                                     RELIABLE_QOS)
        self._event_publisher = self.create_publisher(String, self.topic('mission_events'),
                                                      RELIABLE_QOS)
        self._vehicle: Optional[VehicleStatus] = None
        self._vehicle_stamp: Optional[float] = None
        self._stale_sources: Optional[Tuple[str, ...]] = None
        self.create_subscription(Status, self.topic('vehicle_status'), self._on_status, 10)
        self.create_subscription(String, self.topic('plan_reports'), self._on_plan_report,
                                 RELIABLE_QOS)
        self.create_subscription(String, self.topic('safety_events'), self._on_safety_event,
                                 RELIABLE_QOS)
        self.create_subscription(String, self.topic('safety_status'), self._on_safety_status,
                                 RELIABLE_QOS)
        self.create_subscription(String, self.topic('follower_events'),
                                 self._on_follower_event, RELIABLE_QOS)
        self.controller: Optional[MissionController] = None
        self.create_timer(1.0 / self.config.rates.control, self._tick)
        self.get_logger().info(f'Scenario {self.config.scenario.name}, '
                               f'fly_mission={self.config.scenario.fly_mission}')

    # ------------------------------------------------------------ MissionPort

    def call_service(self, request: ServiceRequest) -> None:
        client = self._service_clients[request.name]
        if not client.service_is_ready():
            self.controller.on_service_result(request.name, False, 'service not available')
            return
        future = client.call_async(self._request_builders[request.name](request.argument))
        future.add_done_callback(lambda done: self._on_service_done(request, done))

    def request_plan(self, goal: Point2D, request_id: int) -> None:
        message = PoseStamped()
        message.header.frame_id = self.config.frames.map
        message.header.stamp.sec, message.header.stamp.nanosec = divmod(
            request_id, NANOSECONDS_PER_SECOND)
        message.pose.position.x, message.pose.position.y = goal
        message.pose.orientation.w = 1.0
        self._goal_publisher.publish(message)

    def publish_state(self, state: MissionState) -> None:
        self._state_publisher.publish(String(data=state.value))
        self.mission_state = state

    def publish_event(self, event: Event) -> None:
        self._event_publisher.publish(String(data=event.to_json()))
        if event.kind == 'state_changed':
            self.get_logger().info(f'{event.data["previous"]} -> {event.data["state"]}: '
                                   f'{event.data["reason"]}')
        elif event.kind in ('waypoint_reached', 'waypoint_skipped', 'goal_moved', 'failsafe',
                            'mission_finished', 'replan_triggered', 'mission_started'):
            self.get_logger().info(f'{event.kind}: {event.data}')

    # ------------------------------------------------------------ inputs

    def _on_service_done(self, request: ServiceRequest, future) -> None:
        if self.controller is None:
            return
        try:
            success, detail = interpret_service_response(request.name, request.argument,
                                                         future.result())
        except Exception as error:  # noqa: B902 - any failure of the call is a failed attempt
            success, detail = False, f'call failed: {error}'
        self.controller.on_service_result(request.name, success, detail)

    def _on_status(self, message: Status) -> None:
        self._vehicle = VehicleStatus(bool(message.armed), int(message.mode),
                                      bool(message.flying))
        self._vehicle_stamp = self.now_seconds()

    def _on_plan_report(self, message: String) -> None:
        if self.controller is not None:
            self.controller.on_plan_report(PlanReport.from_json(message.data))

    def _on_safety_event(self, message: String) -> None:
        if self.controller is not None:
            self.controller.on_safety_event(Event.from_json(message.data))

    def _on_follower_event(self, message: String) -> None:
        if self.controller is not None:
            self.controller.on_follower_event(Event.from_json(message.data))

    def _on_safety_status(self, message: String) -> None:
        self._stale_sources = tuple(Event.from_json(message.data).data['stale_sources'])

    def _missing_interfaces(self) -> List[str]:
        missing = [f'service {self.config.services[key]}'
                   for key, client in self._service_keys().items()
                   if not client.service_is_ready()]
        missing.extend(f'node {name}' for name in missing_nodes(
            self.config.required_nodes, set(self.get_node_names()),
            lambda topic: self.count_publishers(topic) > 0, self.config.node_output_topics))
        return missing

    def _service_keys(self) -> Dict[str, object]:
        clients = self._service_clients
        return {'prearm_check': clients[PREARM], 'mode_switch': clients[GUIDED],
                'arm_motors': clients[ARM], 'takeoff': clients[TAKEOFF]}

    def _tick(self) -> None:
        now = self.now_seconds()
        if now <= 0.0:
            return  # no /clock yet
        if self.controller is None:
            self.controller = MissionController(self.config, self, now)
        vehicle = self._vehicle
        if self._vehicle_stamp is not None and (
                now - self._vehicle_stamp > self.config.data_freshness['vehicle_status']):
            vehicle = None
        self.controller.tick(Observation(now, self.drone_pose(), vehicle, self._stale_sources,
                                         tuple(self._missing_interfaces())))
        self.finish_if_mission_over()


def main(args=None) -> None:
    """Entry point."""
    run_node(MissionManagerNode, args)
