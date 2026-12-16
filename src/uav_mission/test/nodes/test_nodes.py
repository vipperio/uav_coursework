"""Node wiring: messages in, messages out, without the simulator."""

import json
import math
import os

from ardupilot_msgs.msg import Status
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path
import pytest
import rclpy
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

from conftest import Capture, place_drone
from uav_mission.core.mission_messages import Event, PlanReport
from uav_mission.core.mission_state_machine import MissionState
from uav_mission.nodes import node_support
from uav_mission.nodes.mission_logger import MissionLoggerNode
from uav_mission.nodes.mission_manager import MissionManagerNode
from uav_mission.nodes.path_follower import PathFollowerNode
from uav_mission.nodes.planner import PlannerNode
from uav_mission.nodes.safety_monitor import SafetyMonitorNode

S = MissionState


def state_message(state):
    return String(data=state.value)


def deliver_state(node, state):
    """Call the mission state subscription callback directly."""
    for subscription in node.subscriptions:
        if subscription.topic_name == node.topic('mission_state'):
            subscription.callback(state_message(state))
            return
    raise AssertionError('no mission state subscription')


def free_map(node, wall_column=None):
    """20 x 20 cells of 0.5 m around the map origin, optionally a wall column."""
    message = OccupancyGrid()
    message.header.frame_id = 'map'
    message.info.resolution = 0.5
    message.info.width = 20
    message.info.height = 20
    message.info.origin.position.x = -5.0
    message.info.origin.position.y = -5.0
    message.info.origin.orientation.w = 1.0
    data = [0] * 400
    if wall_column is not None:
        for row in range(20):
            data[row * 20 + wall_column] = 100
    message.data = data
    return message


def scan(node, ranges=None, frame='base_scan'):
    message = LaserScan()
    message.header.frame_id = frame
    message.header.stamp = node.get_clock().now().to_msg()
    message.angle_min = -math.pi
    message.angle_increment = math.pi / 4
    message.range_min = 0.08
    message.range_max = 10.0
    message.ranges = ranges if ranges is not None else [8.0] * 8
    return message


def goal_message(x, y, request_id=5):
    message = PoseStamped()
    message.header.frame_id = 'map'
    message.header.stamp.sec, message.header.stamp.nanosec = divmod(request_id, 10 ** 9)
    message.pose.position.x = x
    message.pose.position.y = y
    return message


def reports(capture):
    return [PlanReport.from_json(message.data) for message in capture.messages]


def test_planner_plans_reports_and_detects_a_blocked_path(ros_context):
    node = PlannerNode()
    node._report_publisher = reports_capture = Capture()
    node._path_publisher = paths = Capture()
    node._on_goal(goal_message(3.0, 0.0))
    assert reports(reports_capture)[-1].failure_reason == 'no map yet'
    node._on_map(free_map(node))
    node._on_goal(goal_message(3.0, 0.0))
    assert reports(reports_capture)[-1].failure_reason == 'no drone pose (TF)'
    place_drone(node)
    node._on_scan(scan(node))
    node._on_goal(goal_message(3.0, 0.0, request_id=7))
    report = reports(reports_capture)[-1]
    assert report.success and report.request_id == 7
    path = paths.messages[-1]
    assert path.header.frame_id == 'map'
    assert (path.poses[-1].pose.position.x, path.poses[-1].pose.position.y) == (3.0, 0.0)
    node._check_current_path()  # not following yet: nothing to check
    deliver_state(node, S.FOLLOWING_PATH)
    node._check_current_path()
    assert len(reports_capture.messages) == 3
    node._on_map(free_map(node, wall_column=13))
    node._check_current_path()
    assert reports(reports_capture)[-1].status == 'path_blocked'
    node._check_current_path()  # reported once per path
    assert len(reports_capture.messages) == 4
    node.destroy_node()


def test_planner_rejects_rotated_map_and_works_without_overlay_scan(ros_context):
    node = PlannerNode()
    rotated = free_map(node)
    rotated.info.origin.orientation.z = 0.7
    rotated.info.origin.orientation.w = 0.7
    node._on_map(rotated)
    assert node._grid_map is None
    node._on_map(free_map(node))
    assert node._obstacle_points() == []  # no scan yet
    node._on_scan(scan(node))
    assert node._obstacle_points() == []  # no TF for the sensor
    place_drone(node)
    assert len(node._obstacle_points()) == 0  # all returns beyond the overlay range
    node._on_scan(scan(node, [1.0] * 8))
    assert len(node._obstacle_points()) == 8
    deliver_state(node, S.FOLLOWING_PATH)
    node._path = ((0.0, 0.0), (3.0, 0.0))
    node.tf_buffer.clear()
    node._check_current_path()  # no pose: nothing happens
    node.destroy_node()


def make_follower():
    node = PathFollowerNode()
    node._command_publisher = commands = Capture()
    node._event_publisher = events = Capture()
    return node, commands, events


def straight_path(node):
    message = Path()
    for x in (0.0, 4.0):
        pose = PoseStamped()
        pose.pose.position.x = x
        message.poses.append(pose)
    return message


def test_follower_tracks_holds_and_stops_for_obstacles(ros_context):
    node, commands, events = make_follower()
    node._tick()
    assert commands.messages == []  # silent before takeoff
    place_drone(node, height=0.2)
    deliver_state(node, S.ARMING)
    node._tick()
    deliver_state(node, S.PLANNING)
    node._on_path(Path())  # empty paths are ignored
    node._on_path(straight_path(node))
    deliver_state(node, S.FOLLOWING_PATH)
    place_drone(node, height=2.2)
    node._on_scan(scan(node))
    node._tick()
    command = commands.messages[-1]
    assert command.header.frame_id == 'map'
    assert command.twist.linear.x == pytest.approx(0.6)
    assert command.twist.linear.z == pytest.approx(0.0)  # 0.2 ground + 2.0 = 2.2
    ranges = [8.0] * 8
    ranges[4] = 0.5  # straight ahead (angle 0)
    node._on_scan(scan(node, ranges))
    node._tick()
    node._tick()
    assert commands.messages[-1].twist.linear.x == 0.0
    assert [Event.from_json(m.data).kind for m in events.messages] == ['obstacle_ahead']
    deliver_state(node, S.HOLDING_AT_WAYPOINT)
    assert not node.tracker.has_path
    node._tick()
    assert commands.messages[-1].twist.linear.x == 0.0
    deliver_state(node, S.FOLLOWING_PATH)
    node._tick()  # no path: hold
    assert commands.messages[-1].twist.linear.x == 0.0
    count = len(commands.messages)
    deliver_state(node, S.LANDING)
    node._tick()
    assert len(commands.messages) == count + 1  # one stop at the change, then silent
    node.on_shutdown()
    assert len(commands.messages) == count + 1
    node.destroy_node()


def test_follower_without_tf_sends_no_horizontal_motion(ros_context):
    node, commands, _ = make_follower()
    deliver_state(node, S.FOLLOWING_PATH)
    node._tick()
    assert commands.messages[-1].twist.linear.z == 0.0
    node._send(0.5, 0.0, None)
    assert commands.messages[-1].twist.linear.x == 0.0
    node.on_shutdown()
    assert commands.messages[-1].twist.linear.x == 0.0
    deliver_state(node, S.COMPLETED)
    node._tick()
    assert node.done
    node.destroy_node()


def test_safety_monitor_status_and_events(ros_context):
    node = SafetyMonitorNode()
    node._status_publisher = status = Capture()
    node._event_publisher = events = Capture()
    node._tick()
    first = Event.from_json(status.messages[-1].data)
    assert 'odometry' in first.data['stale_sources'] and 'tf' in first.data['stale_sources']
    place_drone(node)
    node._mark('odometry')
    node._mark('map')
    node._mark('vehicle_status')
    node._on_scan(scan(node, [0.3] + [8.0] * 7))
    deliver_state(node, S.FOLLOWING_PATH)
    node._tick()
    latest = Event.from_json(status.messages[-1].data)
    assert latest.data['stale_sources'] == []
    assert latest.data['min_obstacle_distance'] == pytest.approx(0.3)
    assert [Event.from_json(m.data).kind for m in events.messages] == ['critical_distance']
    deliver_state(node, S.FAILED)
    node._tick()
    assert node.done
    node.destroy_node()


def make_manager():
    node = MissionManagerNode()
    node._state_publisher = states = Capture()
    node._goal_publisher = goals = Capture()
    node._event_publisher = events = Capture()
    return node, states, goals, events


def test_manager_waits_for_services_and_forwards_messages(ros_context):
    node, states, goals, events = make_manager()
    node._tick()
    controller = node.controller
    assert controller.state is S.WAITING_FOR_SYSTEM
    assert states.messages[-1].data == 'waiting_for_system'
    missing = node._missing_interfaces()
    assert 'service /ap/v1/prearm_check' in missing
    node._on_status(Status(armed=False, mode=0, flying=False))
    assert node._vehicle.armed is False
    node._on_safety_status(String(data=Event('safety_status', 1.0,
                                             {'stale_sources': ['map']}).to_json()))
    assert node._stale_sources == ('map',)
    node._on_plan_report(String(data=PlanReport(1, 'failed', False).to_json()))
    node._on_safety_event(String(data=Event('critical_distance', 1.0, {}).to_json()))
    node._on_follower_event(String(data=Event('obstacle_ahead', 1.0, {}).to_json()))
    assert controller.state is S.WAITING_FOR_SYSTEM
    node._vehicle_stamp = -100.0  # status too old: treated as missing
    node._tick()
    node.request_plan((1.5, -2.0), 12_300_000_007)
    goal = goals.messages[-1]
    assert (goal.header.stamp.sec, goal.header.stamp.nanosec) == (12, 300_000_007)
    assert goal.pose.position.x == 1.5 and goal.header.frame_id == 'map'
    node.call_service(controller_request('prearm_check'))
    service_events = [Event.from_json(m.data) for m in events.messages]
    assert service_events[-1].data['detail'] == 'service not available'
    node.publish_event(Event('waypoint_reached', 2.0, {'index': 1}))
    node.publish_event(Event('state_changed', 2.0, {'previous': 'a', 'state': 'b',
                                                    'reason': 'test'}))
    node.destroy_node()


def controller_request(name, argument=None):
    from uav_mission.core.mission_controller import ServiceRequest
    return ServiceRequest(name, argument)


class DoneFuture:
    def __init__(self, result=None, error=None):
        self._result = result
        self._error = error

    def result(self):
        if self._error is not None:
            raise self._error
        return self._result


def test_manager_service_responses(ros_context):
    node, _, _, events = make_manager()
    node._on_service_done(controller_request('arm_motors', True), DoneFuture())  # no controller
    node._tick()
    from ardupilot_msgs.srv import ArmMotors
    node._on_service_done(controller_request('arm_motors', True),
                          DoneFuture(ArmMotors.Response(result=True)))
    node._on_service_done(controller_request('arm_motors', True),
                          DoneFuture(error=RuntimeError('lost')))
    results = [Event.from_json(m.data) for m in events.messages
               if Event.from_json(m.data).kind == 'service_result']
    assert results[0].data['success'] is True
    assert results[1].data['detail'] == 'call failed: lost'
    for name, argument in (('prearm_check', None), ('set_guided_mode', 4),
                           ('set_land_mode', 9), ('arm_motors', True), ('takeoff', 2.0)):
        assert node._request_builders[name](argument) is not None
    node.destroy_node()


def test_manager_ignores_inputs_before_the_first_tick(ros_context):
    node, _, _, _ = make_manager()
    node._on_plan_report(String(data=PlanReport(1, 'failed', False).to_json()))
    node._on_safety_event(String(data=Event('critical_distance', 1.0, {}).to_json()))
    node._on_follower_event(String(data=Event('obstacle_ahead', 1.0, {}).to_json()))
    assert node.controller is None
    node.destroy_node()


def test_logger_writes_the_run_journal(ros_context):
    node = MissionLoggerNode()
    assert node.writer.directory.startswith(str(ros_context))
    node._event_callback('mission')(String(data=Event(
        'mission_started', 1.0, {'start': [0.0, 0.0], 'targets': [[1.0, 0.0]]}).to_json()))
    node._on_plan_report(String(data=PlanReport(1, 'planned', False,
                                                path_length_m=1.0).to_json()))
    odometry = Odometry()
    odometry.pose.pose.orientation.w = 1.0
    node._on_odometry(odometry)
    node._on_scan(scan(node))
    command = TwistStamped()
    command.twist.linear.x = 0.3
    node._on_command(command)
    place_drone(node)
    node._tick()
    deliver_state(node, S.COMPLETED)
    node._tick()
    assert node.done
    node.on_shutdown()  # already written: no second write
    with open(os.path.join(node.writer.directory, 'metrics.json'), encoding='utf-8') as stream:
        report = json.load(stream)
    assert report['final_state'] == 'completed'
    assert report['metrics']['planned_path_length_m'] == 1.0
    node.destroy_node()


def test_logger_repeats_a_write_interrupted_by_the_shutdown(ros_context):
    """A launch shutdown (SIGINT) during the write must not leave a partial journal."""
    node = MissionLoggerNode()
    real_write = node.writer.write
    calls = []

    def interrupted_write(logbook):
        calls.append(logbook)
        if len(calls) == 1:
            raise KeyboardInterrupt
        return real_write(logbook)

    node.writer.write = interrupted_write
    with pytest.raises(KeyboardInterrupt):
        node._write()
    node.on_shutdown()
    assert len(calls) == 2
    assert os.path.exists(os.path.join(node.writer.directory, 'events.jsonl'))
    node.destroy_node()


class _QuickNode(node_support.MissionNode):
    def __init__(self):
        super().__init__('quick_node')
        self.done = True
        self.shutdown_called = False

    def on_shutdown(self):
        type(self).shutdown_called = True


class _FailingNode(node_support.MissionNode):
    def __init__(self):
        raise KeyboardInterrupt


def test_run_node_spins_until_done_and_cleans_up():
    args = ['--ros-args', '--params-file', os.path.join(
        os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))),
        'config', 'mission.yaml')]
    node_support.run_node(_QuickNode, args)
    assert _QuickNode.shutdown_called and not rclpy.ok()
    node_support.run_node(_FailingNode, args)
    assert not rclpy.ok()


def test_subscribe_mission_state_without_callback_and_missing_subscription(ros_context):
    node = SafetyMonitorNode()
    deliver_state(node, S.PLANNING)
    assert node.mission_state is S.PLANNING
    node.on_shutdown()
    with pytest.raises(AssertionError):
        deliver_state(MissionLoggerNodeWithoutState(), S.PLANNING)
    node.destroy_node()


class MissionLoggerNodeWithoutState:
    subscriptions = []

    @staticmethod
    def topic(key):
        return '/mission/state'
