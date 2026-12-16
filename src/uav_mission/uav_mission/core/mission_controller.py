"""Mission logic of the mission manager: one handler per state, no ROS (NFR-5, NFR-11).

The node feeds observations, service results, plan reports and safety events in and executes
what the controller asks through a MissionPort (call a service, request a plan, publish the
state or an event). All times are simulation seconds supplied by the node.
"""

from dataclasses import dataclass
from typing import Callable, Dict, List, Optional, Protocol, Tuple

from .frames import Point2D, Pose3D
from .mission_config import MissionConfig
from .mission_messages import Event, PLAN_STATUS_BLOCKED, PlanReport
from .mission_route import WaypointArrivalMonitor, WaypointSequencer, waypoint_error
from .mission_state_machine import MissionState, MissionStateMachine
from .service_retry import CallDecision, RetrySettings, ServiceCallRetry
from .watchdog import StageTimer

S = MissionState

# Logical service requests; the node maps them to the ArduPilot services.
PREARM = 'prearm_check'
GUIDED = 'set_guided_mode'
ARM = 'arm_motors'
TAKEOFF = 'takeoff'
LAND = 'set_land_mode'

# Data the drone cannot fly without; a lost map only blocks planning.
FLIGHT_CRITICAL_SOURCES = ('odometry', 'scan', 'tf', 'vehicle_status')
# After the takeoff the drone must stay in the air until the landing starts.
HEIGHT_CHECKED_STATES = frozenset({
    MissionState.PLANNING, MissionState.FOLLOWING_PATH, MissionState.HOLDING_AT_WAYPOINT,
    MissionState.WAITING_FOR_REPLAN})
MAP_SOURCE = 'map'

NANOSECONDS_PER_SECOND = 1_000_000_000

# Event kinds reacted to.
SAFETY_CRITICAL_DISTANCE = 'critical_distance'
FOLLOWER_OBSTACLE_AHEAD = 'obstacle_ahead'


@dataclass(frozen=True)
class ServiceRequest:
    """Request for the node: logical name and its argument (mode, altitude, arm flag)."""

    name: str
    argument: object = None


@dataclass(frozen=True)
class VehicleStatus:
    """The part of ardupilot_msgs/Status the mission needs."""

    armed: bool
    mode: int
    flying: bool


@dataclass(frozen=True)
class Observation:
    """Snapshot of the world at one control tick.

    stale_sources is None until the safety monitor has reported at least once;
    missing_interfaces lists services and nodes that are not available yet.
    """

    now: float
    pose: Optional[Pose3D]
    vehicle: Optional[VehicleStatus]
    stale_sources: Optional[Tuple[str, ...]]
    missing_interfaces: Tuple[str, ...] = ()


class MissionPort(Protocol):
    """What the controller asks the node to do."""

    def call_service(self, request: ServiceRequest) -> None:
        """Send the request asynchronously; the result comes via on_service_result."""

    def request_plan(self, goal: Point2D, request_id: int) -> None:
        """Ask the planner for a path from the current position to goal; request_id is the
        request time in nanoseconds (the stamp of the goal message)."""

    def publish_state(self, state: MissionState) -> None:
        """Announce the current mission state."""

    def publish_event(self, event: Event) -> None:
        """Journal an event (FR-13)."""


class MissionController:
    """State handlers, timers and retries of the mission (FR-1, FR-2, FR-4, FR-8, FR-9,
    FR-11, FR-12)."""

    def __init__(self, config: MissionConfig, port: MissionPort, now: float) -> None:
        self.config = config
        self.port = port
        self._now = now
        self._observation = Observation(now, None, None, None)
        self.machine = MissionStateMachine(lambda: self._now)
        self.timers = StageTimer(config.timeouts)
        self.timers.start('system_ready', now)
        self.arrival = WaypointArrivalMonitor(config.waypoint.acceptance_tolerance,
                                              config.waypoint.settle_time)
        self.sequencer: Optional[WaypointSequencer] = None
        self.start_position: Optional[Point2D] = None
        self.ground_height = 0.0
        self.request_id = 0
        self.replan_count = 0
        self._pending_plan_id: Optional[int] = None
        self._leg_has_plan = False
        # Where the current path ends: the checkpoint, or the free point next to it when
        # the planner had to move the goal out of the planning zone.
        self._arrival_point: Optional[Point2D] = None
        self._goal_shift = 0.0
        # Since when every plan of this leg failed because the checkpoint is in the safety
        # zone of an obstacle (None: the last plan did not fail for that reason).
        self._goal_blocked_since: Optional[float] = None
        self._last_failure = ''
        self.skipped_waypoints: List[int] = []
        self._retry: Optional[ServiceCallRetry] = None
        self._retry_name = ''
        self._takeoff_accepted = False
        self._handlers: Dict[MissionState, Callable[[], None]] = {
            S.WAITING_FOR_SYSTEM: self._handle_waiting_for_system,
            S.PREARM_CHECK: self._handle_prearm_check,
            S.SETTING_GUIDED: self._handle_setting_guided,
            S.ARMING: self._handle_arming,
            S.TAKING_OFF: self._handle_taking_off,
            S.PLANNING: self._handle_planning,
            S.FOLLOWING_PATH: self._handle_following_path,
            S.HOLDING_AT_WAYPOINT: self._handle_holding_at_waypoint,
            S.WAITING_FOR_REPLAN: self._handle_waiting_for_replan,
            S.LANDING: self._handle_landing,
            S.WAITING_FOR_LANDING: self._handle_waiting_for_landing,
            S.FAILSAFE_LANDING: self._handle_failsafe_landing,
        }
        port.publish_state(self.state)

    # ----------------------------------------------------------------- inputs

    @property
    def state(self) -> MissionState:
        """Current mission state."""
        return self.machine.state

    @property
    def current_target(self) -> Optional[Point2D]:
        """Checkpoint being flown to (map frame), if the route is loaded."""
        return None if self.sequencer is None else self.sequencer.current_target

    def tick(self, observation: Observation) -> None:
        """Periodic update: global safety checks, then the handler of the current state."""
        self._now = observation.now
        self._observation = observation
        if self.machine.is_terminal:
            return
        if self._check_flight_safety():
            return
        self._handlers[self.state]()

    def on_service_result(self, name: str, success: bool, detail: str = '') -> None:
        """Response of a service requested through the port."""
        self._event('service_result', service=name, success=success, detail=detail)
        if self._retry is not None and self._retry_name == name:
            self._retry.mark_result(success, self._now, detail)
            if success and name == TAKEOFF:
                self._takeoff_accepted = True

    def on_plan_report(self, report: PlanReport) -> None:
        """Planner result for a request, or a notice that the current path is blocked."""
        if report.status == PLAN_STATUS_BLOCKED:
            if self.state is S.FOLLOWING_PATH:
                self._start_replanning(f'path blocked: {report.failure_reason}')
            return
        if self.state is not S.PLANNING or report.request_id != self._pending_plan_id:
            return  # answer to an outdated request
        self._pending_plan_id = None
        if report.success:
            self.timers.stop('replan')
            self._leg_has_plan = True
            self._goal_blocked_since = None
            self._arrival_point = report.path_end or self.current_target
            self._goal_shift = report.goal_shift_m
            if report.goal_shift_m > 0.0:
                self._event('goal_moved', index=self._leg_number,
                            target=list(self.current_target),
                            path_end=list(self._arrival_point), shift=report.goal_shift_m)
            self._transition(S.FOLLOWING_PATH, f'path to checkpoint {self._leg_number} '
                                               f'({report.path_length_m:.2f} m)')
            return
        if not report.goal_blocked:
            self._goal_blocked_since = None
        elif self._goal_blocked_since is None:
            self._goal_blocked_since = self._now
        self._last_failure = report.failure_reason
        self._transition(S.WAITING_FOR_REPLAN, f'planning failed: {report.failure_reason}')

    def on_safety_event(self, event: Event) -> None:
        """Critical distance to an obstacle: stop and replan (8.5)."""
        if event.kind == SAFETY_CRITICAL_DISTANCE and self.state is S.FOLLOWING_PATH:
            self._start_replanning(f'obstacle closer than the critical distance '
                                   f'({event.data.get("distance")})')

    def on_follower_event(self, event: Event) -> None:
        """The follower stopped in front of an obstacle (FR-10): replan (8.4)."""
        if event.kind == FOLLOWER_OBSTACLE_AHEAD and self.state is S.FOLLOWING_PATH:
            self._start_replanning(f'obstacle ahead at {event.data.get("distance")} m')

    # ----------------------------------------------------------------- global checks

    def _check_flight_safety(self) -> bool:
        """Failsafe conditions valid in every airborne state; True if one fired."""
        observation = self._observation
        if not self.machine.is_airborne:
            return False
        if 'mission' in self.timers.expired_stages(self._now):
            self._failsafe('mission timeout')
            return True
        if observation.vehicle is not None and not observation.vehicle.armed and (
                self.state is not S.TAKING_OFF or self._takeoff_accepted):
            self._failsafe('vehicle disarmed unexpectedly')
            return True
        lost = sorted(set(observation.stale_sources or ()) & set(FLIGHT_CRITICAL_SOURCES))
        if lost:
            self._failsafe(f'critical data lost: {", ".join(lost)}')
            return True
        height = self._height_above_ground()
        minimum = self.config.flight.min_flight_height
        if (minimum > 0.0 and self.state in HEIGHT_CHECKED_STATES and height is not None
                and height < minimum):
            self._failsafe(f'height lost: {height:.2f} m above the ground')
            return True
        return False

    def _height_above_ground(self) -> Optional[float]:
        pose = self._observation.pose
        if pose is None:
            return None
        return pose.z - self.ground_height

    # ----------------------------------------------------------------- state handlers

    def _handle_waiting_for_system(self) -> None:
        observation = self._observation
        missing = list(observation.missing_interfaces)
        if observation.stale_sources is None:
            missing.append('safety status')
        else:
            missing.extend(f'fresh {source}' for source in observation.stale_sources)
        if observation.vehicle is None:
            missing.append('vehicle status')
        if observation.pose is None:
            missing.append(f'TF {self.config.frames.map} -> {self.config.frames.base_link}')
        if not missing:
            self._event('system_ready')
            self._transition(S.PREARM_CHECK, 'topics, services, nodes and TF available')
        elif self._expired('system_ready'):
            self._transition(S.FAILED, f'system not ready: {", ".join(missing)}')

    def _handle_prearm_check(self) -> None:
        decision = self._service_step(PREARM, None, self.config.service_calls.prearm)
        if decision is CallDecision.SUCCEEDED:
            self.timers.stop('system_ready')
            if not self.config.scenario.fly_mission:
                self._event('ready_for_mission')
                self._transition(S.COMPLETED, 'readiness check passed, flight not requested')
            else:
                self._transition(S.SETTING_GUIDED, 'prearm check passed')
        elif decision is CallDecision.FAILED or self._expired('system_ready'):
            self._transition(S.FAILED, f'prearm check failed: {self._failure_detail()}')

    def _handle_setting_guided(self) -> None:
        decision = self._service_step(GUIDED, self.config.flight.guided_mode)
        if decision is CallDecision.SUCCEEDED:
            self._transition(S.ARMING, 'GUIDED mode set')
        elif decision is CallDecision.FAILED:
            self._transition(S.FAILED, f'mode switch failed: {self._failure_detail()}')

    def _handle_arming(self) -> None:
        decision = self._service_step(ARM, True)
        if decision is CallDecision.SUCCEEDED:
            self._begin_mission()
        elif decision is CallDecision.FAILED:
            self._transition(S.FAILED, f'arming failed: {self._failure_detail()}')

    def _begin_mission(self) -> None:
        """Fix the start pose, compute the targets (formulas (3), (4)), start the clock."""
        pose = self._observation.pose
        self.start_position = pose.position
        self.ground_height = pose.z
        targets = self.config.route.targets_from_start(self.start_position)
        self.sequencer = WaypointSequencer(targets)
        self.timers.start('mission', self._now)
        self.timers.start('takeoff', self._now)
        self._event('mission_started', start=list(self.start_position),
                    targets=[list(target) for target in targets],
                    ground_height=self.ground_height)
        self._transition(S.TAKING_OFF, 'armed')

    def _handle_taking_off(self) -> None:
        decision = self._service_step(TAKEOFF, self.config.flight.takeoff_altitude)
        if decision is CallDecision.FAILED:
            self._failsafe(f'takeoff request failed: {self._failure_detail()}')
            return
        flight = self.config.flight
        pose = self._observation.pose
        altitude = None if pose is None else pose.z - self.ground_height
        if (decision is CallDecision.SUCCEEDED and altitude is not None
                and altitude >= flight.takeoff_reached_ratio * flight.takeoff_altitude):
            self.timers.stop('takeoff')
            self._event('takeoff_completed', altitude=altitude)
            self._start_leg()
        elif self._expired('takeoff'):
            self._failsafe('takeoff timeout')

    def _start_leg(self) -> None:
        self._leg_has_plan = False
        self._arrival_point = None
        self._goal_shift = 0.0
        self._goal_blocked_since = None
        self.arrival.reset()
        self.timers.start('leg', self._now)
        self._transition(S.PLANNING, f'leg to checkpoint {self._leg_number}')

    def _handle_planning(self) -> None:
        if self._leg_failed():
            return
        if not self.timers.is_running('replan'):
            self.timers.start('replan', self._now)
        if self._expired('replan'):
            self._failsafe('no path within the replanning timeout')
            return
        if self._pending_plan_id is not None:
            return
        if MAP_SOURCE in (self._observation.stale_sources or ()):
            return  # wait for a fresh map; the replanning timeout guards the wait
        self.request_id = time_to_request_id(self._now)
        self._pending_plan_id = self.request_id
        self.port.request_plan(self.current_target, self.request_id)
        self._event('plan_requested', request_id=self.request_id,
                    goal=list(self.current_target), is_replan=self._leg_has_plan)

    def _handle_following_path(self) -> None:
        if self._leg_failed():
            return
        pose = self._observation.pose
        if pose is None:
            return
        if self.arrival.update(pose.position, self._arrival_point or self.current_target,
                               self._now):
            index = self.sequencer.index
            error = waypoint_error(pose.position, self.current_target)
            self.timers.stop('leg')
            self._event('waypoint_reached', index=index + 1, target=list(self.current_target),
                        actual=list(pose.position), error=error, goal_shift=self._goal_shift)
            self._transition(S.HOLDING_AT_WAYPOINT,
                             f'checkpoint {index + 1} reached, error {error:.3f} m')

    def _handle_holding_at_waypoint(self) -> None:
        if self.machine.time_in_state() < self.config.waypoint.hold_time:
            return
        self._next_leg('last checkpoint reached')

    def _next_leg(self, reason_to_land: str) -> None:
        self.sequencer.advance()
        if self.sequencer.is_finished:
            self._transition(S.LANDING, reason_to_land)
        else:
            self._start_leg()

    def _checkpoint_blocked_too_long(self) -> bool:
        skip_after = self.config.replanning.skip_blocked_waypoint_after
        return (skip_after > 0.0 and self._goal_blocked_since is not None
                and self._now - self._goal_blocked_since >= skip_after)

    def _skip_waypoint(self, reason: str) -> None:
        """The checkpoint stayed in an obstacle's safety zone: give it up, fly to the next.

        Hovering there would break the safety margin; the drone stays where it is (outside
        the zone) and the next leg is planned from here.
        """
        index = self._leg_number
        self.skipped_waypoints.append(index)
        self.timers.stop('replan')
        self._event('waypoint_skipped', index=index, target=list(self.current_target),
                    reason=reason,
                    blocked_for=self._now - self._goal_blocked_since)
        self._next_leg(f'checkpoint {index} skipped ({reason}), no checkpoint left')

    def _handle_waiting_for_replan(self) -> None:
        if self._leg_failed():
            return
        if self._checkpoint_blocked_too_long():
            self._skip_waypoint(self._last_failure)
        elif self._expired('replan'):
            self._failsafe('no path within the replanning timeout')
        elif self.machine.time_in_state() >= self.config.replanning.retry_delay:
            self._transition(S.PLANNING, 'retry planning')

    def _handle_landing(self) -> None:
        decision = self._service_step(LAND, self.config.flight.land_mode)
        if decision is CallDecision.SUCCEEDED:
            self.timers.start('landing', self._now)
            self._transition(S.WAITING_FOR_LANDING, 'LAND mode set')
        elif decision is CallDecision.FAILED:
            self._failsafe(f'land mode request failed: {self._failure_detail()}')

    def _handle_waiting_for_landing(self) -> None:
        vehicle = self._observation.vehicle
        if vehicle is not None and not vehicle.armed:
            skipped = ', '.join(str(index) for index in self.skipped_waypoints)
            self._finish(S.COMPLETED, 'landed and disarmed' + (
                f', skipped checkpoint(s) {skipped}' if skipped else ''), success=True)
        elif self._expired('landing'):
            self._failsafe('landing timeout')

    def _handle_failsafe_landing(self) -> None:
        vehicle = self._observation.vehicle
        if vehicle is not None and not vehicle.armed:
            self._finish(S.FAILED, 'failsafe landing finished, disarmed', success=False)
            return
        if self._expired('landing'):
            self._finish(S.FAILED, 'failsafe landing not confirmed in time', success=False)
            return
        if self._service_step(LAND, self.config.flight.land_mode) is CallDecision.FAILED:
            self._retry.reset()  # keep asking for LAND until the landing timeout

    # ----------------------------------------------------------------- helpers

    @property
    def _leg_number(self) -> int:
        return self.sequencer.index + 1

    def _leg_failed(self) -> bool:
        if self._expired('leg'):
            self._failsafe(f'leg {self._leg_number} timeout')
            return True
        return False

    def _start_replanning(self, reason: str) -> None:
        self.replan_count += 1
        self.arrival.reset()
        self._event('replan_triggered', reason=reason, replan_count=self.replan_count)
        self._transition(S.WAITING_FOR_REPLAN, reason)

    def _failsafe(self, reason: str) -> None:
        self._event('failsafe', reason=reason)
        self.timers = StageTimer(self.config.timeouts)
        self.timers.start('landing', self._now)
        self._transition(S.FAILSAFE_LANDING, reason)

    def _finish(self, state: MissionState, reason: str, success: bool) -> None:
        reached = 0 if self.sequencer is None else self.sequencer.index
        self._event('mission_finished', success=success and not self.skipped_waypoints,
                    waypoints_reached=reached - len(self.skipped_waypoints),
                    skipped_waypoints=list(self.skipped_waypoints),
                    replan_count=self.replan_count)
        self._transition(state, reason)

    def _expired(self, stage: str) -> bool:
        return stage in self.timers.expired_stages(self._now)

    def _service_step(self, name: str, argument: object,
                      settings: Optional[RetrySettings] = None) -> CallDecision:
        """Drive the retry policy of the service request of the current state."""
        if self._retry is None:
            self._retry = ServiceCallRetry(settings or self.config.service_calls.default)
            self._retry_name = name
        decision = self._retry.next_action(self._now)
        if decision is CallDecision.CALL:
            self._retry.mark_called(self._now)
            self._event('service_call', service=name, argument=argument,
                        attempt=self._retry.attempts)
            self.port.call_service(ServiceRequest(name, argument))
            return CallDecision.WAIT
        return decision

    def _failure_detail(self) -> str:
        """Attempts and last failure of the service request of the current state."""
        return f'{self._retry.attempts} attempt(s), last: {self._retry.last_failure}'

    def _transition(self, state: MissionState, reason: str) -> None:
        previous = self.state
        self.machine.transition_to(state, reason)
        self._retry = None
        self._pending_plan_id = None
        self._event('state_changed', previous=previous.value, state=state.value, reason=reason)
        self.port.publish_state(state)

    def _event(self, kind: str, **data) -> None:
        self.port.publish_event(Event(kind, self._now, data))


def time_to_request_id(now: float) -> int:
    """Planning requests are identified by their time stamp in nanoseconds."""
    return int(round(now * NANOSECONDS_PER_SECOND))


def interpret_service_response(name: str, argument: object, response) -> Tuple[bool, str]:
    """Success and detail of an ArduPilot service response (duck-typed messages).

    A mode switch only counts when the vehicle reports the requested mode afterwards.
    """
    if name == PREARM:
        return bool(response.success), str(response.message)
    if name in (GUIDED, LAND):
        success = bool(response.status) and response.curr_mode == argument
        return success, f'current mode {response.curr_mode}'
    if name == ARM:
        return bool(response.result), ''
    if name == TAKEOFF:
        return bool(response.status), ''
    raise ValueError(f'Unknown service request: {name}')
