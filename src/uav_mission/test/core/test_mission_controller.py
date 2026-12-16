import copy
import os
from types import SimpleNamespace

import pytest

from uav_mission.core.frames import Pose3D
from uav_mission.core.mission_config import (
    extract_ros_parameters, mission_config_from_parameters)
from uav_mission.core.mission_controller import (
    ARM, GUIDED, interpret_service_response, LAND, MissionController, Observation, PREARM,
    TAKEOFF, time_to_request_id, VehicleStatus)
from uav_mission.core.mission_messages import (
    Event, PLAN_STATUS_BLOCKED, PLAN_STATUS_FAILED, PLAN_STATUS_PLANNED, PlanReport)
from uav_mission.core.mission_state_machine import MissionState
import yaml

S = MissionState
GROUND = 0.2
ARMED = VehicleStatus(armed=True, mode=4, flying=True)
DISARMED = VehicleStatus(armed=False, mode=4, flying=False)


class FakePort:
    """Records what the controller asks for."""

    def __init__(self):
        self.calls = []
        self.plans = []
        self.states = []
        self.events = []

    def call_service(self, request):
        self.calls.append(request)

    def request_plan(self, goal, request_id):
        self.plans.append((goal, request_id))

    def publish_state(self, state):
        self.states.append(state)

    def publish_event(self, event):
        self.events.append(event)

    def kinds(self):
        return [event.kind for event in self.events]


def load_parameters(config_dir):
    with open(os.path.join(config_dir, 'mission.yaml'), encoding='utf-8') as stream:
        return copy.deepcopy(dict(extract_ros_parameters(yaml.safe_load(stream))))


class Mission:
    """Controller plus helpers that move simulation time forward."""

    def __init__(self, parameters):
        self.config = mission_config_from_parameters(parameters)
        self.port = FakePort()
        self.now = 1.0
        self.pose = Pose3D(0.0, 0.0, GROUND, 0.0)
        self.vehicle = DISARMED
        self.stale = ()
        self.missing = ()
        self.controller = MissionController(self.config, self.port, self.now)

    @property
    def state(self):
        return self.controller.state

    def tick(self, advance=0.1, **changes):
        self.now += advance
        for name, value in changes.items():
            setattr(self, name, value)
        self.controller.tick(Observation(self.now, self.pose, self.vehicle, self.stale,
                                         self.missing))

    def answer(self, name, success=True, detail=''):
        assert self.port.calls[-1].name == name
        self.controller.on_service_result(name, success, detail)

    def service_step(self, name, success=True):
        """Tick (sends the call), answer, tick (reacts)."""
        self.tick()
        self.answer(name, success)
        self.tick()

    def ready(self):
        self.tick()
        assert self.state is S.PREARM_CHECK
        self.service_step(PREARM)

    def take_off(self):
        self.ready()
        self.service_step(GUIDED)
        self.vehicle = ARMED
        self.service_step(ARM)
        assert self.state is S.TAKING_OFF
        self.tick()
        self.answer(TAKEOFF)
        self.tick(pose=Pose3D(0.0, 0.0, GROUND + self.config.takeoff_altitude, 0.0))
        assert self.state is S.PLANNING

    def plan_reply(self, status=PLAN_STATUS_PLANNED, request_id=None, reason='', **fields):
        if request_id is None:
            request_id = self.port.plans[-1][1]
        self.controller.on_plan_report(PlanReport(request_id, status, False,
                                                  path_length_m=2.0, failure_reason=reason,
                                                  **fields))

    def fly_leg(self):
        """PLANNING -> FOLLOWING_PATH -> arrival -> HOLDING_AT_WAYPOINT -> next."""
        self.tick()
        self.plan_reply()
        assert self.state is S.FOLLOWING_PATH
        target = self.controller.current_target
        self.tick(pose=Pose3D(target[0] + 0.05, target[1], self.pose.z, 0.0))
        self.tick(advance=self.config.waypoint.settle_time)
        assert self.state is S.HOLDING_AT_WAYPOINT
        self.tick(advance=self.config.waypoint.hold_time)


@pytest.fixture
def parameters(config_dir):
    return load_parameters(config_dir)


@pytest.fixture
def mission(parameters):
    return Mission(parameters)


def test_full_mission_reaches_every_checkpoint_and_lands(mission):
    assert mission.port.states == [S.WAITING_FOR_SYSTEM]
    mission.take_off()
    start_event = next(e for e in mission.port.events if e.kind == 'mission_started')
    assert start_event.data['targets'][0] == pytest.approx([-4.6, -0.8])
    assert start_event.data['ground_height'] == GROUND
    for _ in range(5):
        mission.fly_leg()
    assert mission.state is S.LANDING
    mission.service_step(LAND)
    assert mission.state is S.WAITING_FOR_LANDING
    mission.tick()
    assert mission.state is S.WAITING_FOR_LANDING
    mission.tick(vehicle=DISARMED)
    assert mission.state is S.COMPLETED
    finished = [e for e in mission.port.events if e.kind == 'mission_finished']
    assert finished[0].data == {'success': True, 'waypoints_reached': 5, 'replan_count': 0,
                                'skipped_waypoints': []}
    reached = [e for e in mission.port.events if e.kind == 'waypoint_reached']
    assert [e.data['index'] for e in reached] == [1, 2, 3, 4, 5]
    assert all(e.data['error'] == pytest.approx(0.05) for e in reached)
    assert [call.name for call in mission.port.calls] == [
        PREARM, GUIDED, ARM, TAKEOFF, LAND]
    assert mission.port.calls[1].argument == mission.config.flight.guided_mode
    assert mission.port.calls[3].argument == mission.config.takeoff_altitude
    events_before = len(mission.port.events)
    mission.tick()
    assert len(mission.port.events) == events_before


def test_readiness_waits_for_every_interface(mission):
    mission.tick(missing=('node planner',))
    mission.tick(missing=(), stale=None)
    mission.tick(stale=('map',))
    mission.tick(stale=(), pose=None)
    mission.controller.tick(Observation(mission.now + 0.1, mission.pose, None, ()))
    assert mission.state is S.WAITING_FOR_SYSTEM
    mission.tick(pose=Pose3D(0.0, 0.0, GROUND, 0.0))
    assert mission.state is S.PREARM_CHECK
    assert 'system_ready' in mission.port.kinds()


def test_system_not_ready_in_time_fails(mission):
    mission.tick(missing=('service /ap/v1/arm_motors',))
    mission.tick(advance=mission.config.timeouts['system_ready'] + 1.0)
    assert mission.state is S.FAILED
    assert 'arm_motors' in mission.controller.machine.history[-1].reason


def test_readiness_only_scenario_completes_without_flight(parameters):
    parameters['scenario']['fly_mission'] = False
    mission = Mission(parameters)
    mission.ready()
    assert mission.state is S.COMPLETED
    assert 'ready_for_mission' in mission.port.kinds()
    assert [call.name for call in mission.port.calls] == [PREARM]


def test_prearm_is_retried_until_it_passes(mission):
    mission.tick()
    mission.tick()
    mission.answer(PREARM, False, 'Vehicle is Not Armable')
    mission.tick(advance=0.5)
    assert len(mission.port.calls) == 1
    mission.tick(advance=0.6)
    assert len(mission.port.calls) == 2
    mission.answer(PREARM)
    mission.tick()
    assert mission.state is S.SETTING_GUIDED


def test_prearm_failing_every_attempt_fails(parameters):
    parameters['service_calls']['prearm_max_attempts'] = 2
    mission = Mission(parameters)
    mission.tick()
    for _ in range(2):
        mission.tick(advance=1.1)
        mission.answer(PREARM, False, 'Vehicle is Not Armable')
    mission.tick(advance=1.1)
    assert mission.state is S.FAILED
    assert 'Not Armable' in mission.controller.machine.history[-1].reason


@pytest.mark.parametrize('failing, expected', [(GUIDED, 'mode switch'), (ARM, 'arming')])
def test_mode_or_arm_rejected_three_times_fails_on_ground(mission, failing, expected):
    mission.ready()
    if failing == ARM:
        mission.service_step(GUIDED)
    for _ in range(3):
        mission.tick(advance=1.1)
        mission.answer(failing, False)
    mission.tick(advance=1.1)
    assert mission.state is S.FAILED
    assert expected in mission.controller.machine.history[-1].reason


def test_unanswered_service_call_times_out_and_is_retried(mission):
    mission.ready()
    mission.tick()
    assert mission.port.calls[-1].name == GUIDED
    mission.tick(advance=mission.config.service_calls.default.call_timeout + 0.1)
    mission.tick(advance=mission.config.service_calls.default.retry_delay + 0.1)
    assert [call.name for call in mission.port.calls].count(GUIDED) == 2
    mission.controller.on_service_result(PREARM, True)  # stale answer of another request
    assert mission.state is S.SETTING_GUIDED


def go_to_takeoff(mission):
    mission.ready()
    mission.service_step(GUIDED)
    mission.vehicle = ARMED
    mission.service_step(ARM)
    assert mission.state is S.TAKING_OFF


def test_disarmed_before_takeoff_is_accepted_is_not_a_failsafe(mission):
    go_to_takeoff(mission)
    mission.tick(vehicle=DISARMED)  # the status topic may lag behind the arm response
    assert mission.state is S.TAKING_OFF


def test_takeoff_request_rejected_leads_to_failsafe_landing(mission):
    go_to_takeoff(mission)
    for _ in range(3):
        mission.tick(advance=1.1)
        mission.answer(TAKEOFF, False)
    mission.tick(advance=1.1)
    assert mission.state is S.FAILSAFE_LANDING
    mission.tick()
    assert mission.port.calls[-1].name == LAND
    mission.answer(LAND)
    mission.tick(vehicle=DISARMED)
    assert mission.state is S.FAILED
    finished = [e for e in mission.port.events if e.kind == 'mission_finished']
    assert finished[-1].data['success'] is False


def test_takeoff_timeout_leads_to_failsafe(mission):
    go_to_takeoff(mission)
    mission.tick(vehicle=ARMED)
    mission.answer(TAKEOFF)
    mission.tick(pose=Pose3D(0.0, 0.0, GROUND + 0.5, 0.0))
    assert mission.state is S.TAKING_OFF
    mission.tick(advance=mission.config.timeouts['takeoff'] + 1.0)
    assert mission.state is S.FAILSAFE_LANDING


def test_unexpected_disarm_in_flight(mission):
    mission.take_off()
    mission.tick(vehicle=DISARMED)
    assert mission.state is S.FAILSAFE_LANDING
    mission.tick()
    assert mission.state is S.FAILED


def test_height_lost_after_takeoff_triggers_failsafe(mission):
    mission.take_off()
    mission.tick(pose=Pose3D(0.0, 0.0, GROUND + 1.5, 0.0))  # still above 1.0 m: no failsafe
    assert mission.state is not S.FAILSAFE_LANDING
    mission.tick(pose=Pose3D(0.0, 0.0, GROUND + 0.1, 0.0))
    assert mission.state is S.FAILSAFE_LANDING
    assert 'height lost' in mission.controller.machine.history[-1].reason


@pytest.mark.parametrize('source', ['odometry', 'scan', 'tf', 'vehicle_status'])
def test_loss_of_flight_critical_data_triggers_failsafe(mission, source):
    mission.take_off()
    mission.tick(stale=(source,))
    assert mission.state is S.FAILSAFE_LANDING
    assert source in mission.controller.machine.history[-1].reason


def test_stale_map_postpones_planning_until_the_replan_timeout(mission):
    mission.take_off()
    mission.tick(stale=('map',))
    assert mission.state is S.PLANNING and mission.port.plans == []
    mission.tick(advance=mission.config.timeouts['replan'] + 1.0)
    assert mission.state is S.FAILSAFE_LANDING


def test_failed_plan_is_retried_after_a_pause(mission):
    mission.take_off()
    mission.tick()
    first_id = mission.port.plans[-1][1]
    mission.plan_reply(PLAN_STATUS_FAILED, reason='no path')
    assert mission.state is S.WAITING_FOR_REPLAN
    mission.tick(advance=0.5)
    assert mission.state is S.WAITING_FOR_REPLAN
    mission.tick(advance=mission.config.replanning.retry_delay)
    assert mission.state is S.PLANNING
    mission.tick()
    assert mission.port.plans[-1][1] != first_id
    mission.plan_reply(request_id=first_id)  # outdated answer
    assert mission.state is S.PLANNING
    mission.plan_reply()
    assert mission.state is S.FOLLOWING_PATH


def test_no_path_within_replan_timeout_lands(mission):
    mission.take_off()
    mission.tick()
    mission.plan_reply(PLAN_STATUS_FAILED)
    mission.tick(advance=mission.config.timeouts['replan'] + 1.0)
    assert mission.state is S.FAILSAFE_LANDING
    assert 'replanning timeout' in mission.controller.machine.history[-1].reason


def test_unanswered_planning_request_hits_the_replan_timeout(mission):
    mission.take_off()
    mission.tick()
    mission.tick(advance=mission.config.timeouts['replan'] + 1.0)
    assert mission.state is S.FAILSAFE_LANDING


def follow(mission):
    mission.take_off()
    mission.tick()
    mission.plan_reply()
    assert mission.state is S.FOLLOWING_PATH


def test_blocked_path_triggers_replan_and_new_request(mission):
    follow(mission)
    mission.controller.on_plan_report(PlanReport(1, PLAN_STATUS_BLOCKED, False,
                                                 failure_reason='cell (3, 4)'))
    assert mission.state is S.WAITING_FOR_REPLAN
    assert mission.controller.replan_count == 1
    mission.tick(advance=mission.config.replanning.retry_delay + 0.1)
    mission.tick()
    requested = [e for e in mission.port.events if e.kind == 'plan_requested']
    assert requested[-1].data['is_replan'] is True


def test_blocked_notice_outside_following_is_ignored(mission):
    mission.take_off()
    mission.controller.on_plan_report(PlanReport(1, PLAN_STATUS_BLOCKED, False))
    assert mission.state is S.PLANNING


@pytest.mark.parametrize('handler, kind', [
    ('on_safety_event', 'critical_distance'), ('on_follower_event', 'obstacle_ahead')])
def test_obstacle_events_stop_and_replan(mission, handler, kind):
    follow(mission)
    getattr(mission.controller, handler)(Event('other', mission.now, {}))
    assert mission.state is S.FOLLOWING_PATH
    getattr(mission.controller, handler)(Event(kind, mission.now, {'distance': 0.4}))
    assert mission.state is S.WAITING_FOR_REPLAN
    assert '0.4' in mission.controller.machine.history[-1].reason


def test_following_without_pose_waits(mission):
    follow(mission)
    mission.tick(pose=None)
    assert mission.state is S.FOLLOWING_PATH


def test_leg_timeout_leads_to_failsafe(mission):
    follow(mission)
    mission.tick(advance=mission.config.timeouts['leg'] + 1.0)
    assert mission.state is S.FAILSAFE_LANDING
    assert 'leg 1 timeout' in mission.controller.machine.history[-1].reason


@pytest.mark.parametrize('state_setup', ['planning', 'waiting'])
def test_leg_timeout_in_planning_states(mission, state_setup):
    mission.take_off()
    if state_setup == 'waiting':
        mission.tick()
        mission.plan_reply(PLAN_STATUS_FAILED)
        assert mission.state is S.WAITING_FOR_REPLAN
    mission.controller.timers.timeouts['replan'] = 1e6
    mission.tick(advance=mission.config.timeouts['leg'] + 1.0)
    assert mission.state is S.FAILSAFE_LANDING


def test_mission_timeout(parameters):
    parameters['timeouts']['mission'] = 5.0
    mission = Mission(parameters)
    follow(mission)
    mission.tick(advance=6.0)
    assert mission.state is S.FAILSAFE_LANDING
    assert 'mission timeout' in mission.controller.machine.history[-1].reason


def land(mission):
    mission.take_off()
    for _ in range(5):
        mission.fly_leg()
    assert mission.state is S.LANDING


def test_land_mode_rejected_leads_to_failsafe(mission):
    land(mission)
    for _ in range(3):
        mission.tick(advance=1.1)
        mission.answer(LAND, False)
    mission.tick(advance=1.1)
    assert mission.state is S.FAILSAFE_LANDING


def test_landing_timeout_and_failsafe_timeout(mission):
    land(mission)
    mission.service_step(LAND)
    mission.tick(advance=mission.config.timeouts['landing'] + 1.0)
    assert mission.state is S.FAILSAFE_LANDING
    mission.tick(advance=mission.config.timeouts['landing'] + 1.0)
    assert mission.state is S.FAILED
    assert 'not confirmed' in mission.controller.machine.history[-1].reason


def test_failsafe_keeps_asking_for_land_mode(mission):
    mission.take_off()
    mission.tick(stale=('scan',))
    for _ in range(4):
        mission.tick(advance=1.1)
        mission.answer(LAND, False)
    mission.tick(advance=1.1)
    assert mission.state is S.FAILSAFE_LANDING
    # 3 attempts of the first request, then the policy restarts: the 4th call goes out.
    assert [call.name for call in mission.port.calls].count(LAND) == 4


def test_time_to_request_id():
    assert time_to_request_id(12.5) == 12_500_000_000


@pytest.mark.parametrize('name, argument, response, expected', [
    (PREARM, None, SimpleNamespace(success=True, message='ok'), (True, 'ok')),
    (GUIDED, 4, SimpleNamespace(status=True, curr_mode=4), (True, 'current mode 4')),
    (GUIDED, 4, SimpleNamespace(status=True, curr_mode=0), (False, 'current mode 0')),
    (LAND, 9, SimpleNamespace(status=False, curr_mode=9), (False, 'current mode 9')),
    (ARM, True, SimpleNamespace(result=True), (True, '')),
    (TAKEOFF, 2.0, SimpleNamespace(status=False), (False, '')),
])
def test_interpret_service_response(name, argument, response, expected):
    assert interpret_service_response(name, argument, response) == expected


def test_interpret_unknown_service_raises():
    with pytest.raises(ValueError):
        interpret_service_response('reboot', None, SimpleNamespace())


def test_waiting_for_plan_and_hover_time_do_not_repeat_requests(mission):
    mission.take_off()
    mission.tick()
    mission.tick()  # the request is still pending: no second request
    assert len(mission.port.plans) == 1
    mission.plan_reply()
    target = mission.controller.current_target
    mission.tick(pose=Pose3D(target[0], target[1], mission.pose.z, 0.0))
    mission.tick(advance=mission.config.waypoint.settle_time)
    assert mission.state is S.HOLDING_AT_WAYPOINT
    mission.tick(advance=0.1)  # hold time not over yet
    assert mission.state is S.HOLDING_AT_WAYPOINT and len(mission.port.plans) == 1


def blocked_checkpoint_reply(mission):
    mission.plan_reply(PLAN_STATUS_FAILED, reason='goal is in the safety margin of an obstacle',
                       goal_blocked=True)


def test_checkpoint_in_an_obstacle_zone_is_skipped_and_the_mission_goes_on(mission):
    mission.take_off()
    mission.fly_leg()
    mission.tick()
    blocked_target = mission.controller.current_target
    delay = mission.config.replanning.skip_blocked_waypoint_after
    started = mission.now
    while mission.controller.current_target == blocked_target:
        if mission.state is S.PLANNING and mission.controller._pending_plan_id is not None:
            blocked_checkpoint_reply(mission)
            assert mission.state is S.WAITING_FOR_REPLAN
        mission.tick(advance=0.5)
        assert mission.now - started < mission.config.timeouts['replan']
    assert mission.state is S.PLANNING
    skipped = [e for e in mission.port.events if e.kind == 'waypoint_skipped']
    assert len(skipped) == 1 and skipped[0].data['index'] == 2
    assert skipped[0].data['target'] == list(blocked_target)
    assert skipped[0].data['blocked_for'] >= delay
    assert 'safety margin' in skipped[0].data['reason']
    assert mission.controller.skipped_waypoints == [2]
    for _ in range(3):
        mission.fly_leg()
    assert mission.state is S.LANDING
    mission.service_step(LAND)
    mission.tick(vehicle=DISARMED)
    assert mission.state is S.COMPLETED
    assert 'skipped checkpoint(s) 2' in mission.controller.machine.history[-1].reason
    finished = [e for e in mission.port.events if e.kind == 'mission_finished'][0].data
    assert finished == {'success': False, 'waypoints_reached': 4, 'replan_count': 0,
                        'skipped_waypoints': [2]}


def test_skipping_the_last_checkpoint_lands(mission):
    mission.take_off()
    for _ in range(4):
        mission.fly_leg()
    mission.tick()
    blocked_checkpoint_reply(mission)
    mission.tick(advance=mission.config.replanning.skip_blocked_waypoint_after)
    assert mission.state is S.LANDING
    assert 'checkpoint 5 skipped' in mission.controller.machine.history[-1].reason


def test_other_failure_resets_the_blocked_checkpoint_clock(mission):
    mission.take_off()
    mission.tick()
    blocked_checkpoint_reply(mission)
    assert mission.controller._goal_blocked_since is not None
    mission.tick(advance=mission.config.replanning.retry_delay)
    mission.tick()
    mission.plan_reply(PLAN_STATUS_FAILED, reason='no path')
    assert mission.controller._goal_blocked_since is None


def test_skipping_disabled_keeps_the_failsafe(parameters):
    parameters['replanning']['skip_blocked_waypoint_after'] = 0.0
    mission = Mission(parameters)
    mission.take_off()
    mission.tick()
    blocked_checkpoint_reply(mission)
    mission.tick(advance=mission.config.timeouts['replan'] + 1.0)
    assert mission.state is S.FAILSAFE_LANDING
    assert mission.controller.skipped_waypoints == []


def test_moved_goal_is_reached_at_the_end_of_the_path(mission):
    mission.take_off()
    mission.tick()
    target = mission.controller.current_target
    end = (target[0] + 0.3, target[1])
    mission.plan_reply(path_end=end, goal_shift_m=0.3)
    moved = [e for e in mission.port.events if e.kind == 'goal_moved']
    assert moved[0].data['shift'] == 0.3 and moved[0].data['path_end'] == list(end)
    mission.tick(pose=Pose3D(end[0], end[1], mission.pose.z, 0.0))
    mission.tick(advance=mission.config.waypoint.settle_time)
    assert mission.state is S.HOLDING_AT_WAYPOINT
    reached = [e for e in mission.port.events if e.kind == 'waypoint_reached'][0].data
    assert reached['error'] == pytest.approx(0.3) and reached['goal_shift'] == 0.3
