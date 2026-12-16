"""obstacle_placer and sensor_relay wiring, without the simulator (Gazebo call stubbed)."""

from nav_msgs.msg import Odometry
import pytest
import rclpy
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

from conftest import Capture, place_drone
from uav_mission.core.mission_messages import Event
from uav_mission.core.mission_state_machine import MissionState as S
from uav_mission.nodes import obstacle_placer
from uav_mission.nodes.obstacle_placer import ObstaclePlacerNode
from uav_mission.nodes.sensor_relay import SensorRelayNode
from test_nodes import deliver_state

OBSTACLE_ARGS = ['-p', 'obstacles.names:=[box]', '-p', 'obstacles.x:=[9.4]',
                 '-p', 'obstacles.y:=[1.8]', '-p', 'obstacles.size_x:=[0.4]',
                 '-p', 'obstacles.size_y:=[0.4]', '-p', 'obstacles.height:=[4.0]',
                 '-p', 'obstacles.trigger:=[following]', '-p', 'obstacles.trigger_leg:=[2]',
                 '-p', 'obstacles.trigger_delay:=[0.0]',
                 '-p', 'obstacles.relative_to_drone:=[false]']
RELAY_ARGS = ['-p', 'sensor_dropout.names:=[scan]', '-p', 'sensor_dropout.input_topics:=[/scan]',
              '-p', 'sensor_dropout.output_topics:=[/relay/scan]',
              '-p', 'sensor_dropout.message_types:=[sensor_msgs/msg/LaserScan]',
              '-p', 'sensor_dropout.trigger:=[following]',
              '-p', 'sensor_dropout.trigger_leg:=[1]',
              '-p', 'sensor_dropout.trigger_delay:=[0.0]',
              '-p', 'sensor_dropout.duration:=[0.0]']


class FakeProcess:
    def __init__(self, command, **kwargs):
        self.command = command
        self.returncode = None

    def poll(self):
        if self.returncode is None:
            self.returncode = 0
            return None  # still running at the first look
        return self.returncode

    def communicate(self):
        return ('data: true\n', None)


@pytest.fixture
def extra_args(request, monkeypatch, tmp_path):
    from conftest import MISSION_YAML
    rclpy.init(args=['--ros-args', '--params-file', MISSION_YAML,
                     '-p', 'logging.finish_delay:=0.0', *request.param])
    monkeypatch.setattr(obstacle_placer.subprocess, 'Popen', FakeProcess)
    yield
    rclpy.shutdown()


def mission_event(node, kind, **data):
    for subscription in node.subscriptions:
        if subscription.topic_name == node.topic('mission_events'):
            subscription.callback(String(data=Event(kind, 1.0, data).to_json()))


@pytest.mark.parametrize('extra_args', [OBSTACLE_ARGS], indirect=True)
def test_obstacle_placer_creates_the_box_on_its_leg(extra_args):
    node = ObstaclePlacerNode()
    node._event_publisher = events = Capture()
    place_drone(node)
    odometry = Odometry()
    odometry.pose.pose.position.x = 8.4
    odometry.pose.pose.position.y = 1.8
    node._on_odometry(odometry)
    mission_event(node, 'mission_started', targets=[[1.0, 0.0], [1.0, 0.3]])
    deliver_state(node, S.FOLLOWING_PATH)
    node._tick()
    assert events.messages == []  # leg 1: not yet
    mission_event(node, 'waypoint_skipped', index=1)  # a skipped checkpoint also ends leg 1
    node._tick()
    kinds = [Event.from_json(message.data) for message in events.messages]
    requested = kinds[0]
    assert requested.kind == 'obstacle_requested' and requested.data['centre_world'] == [9.4, 1.8]
    assert len(requested.data['warnings']) == 2  # both checkpoints inside the margin
    assert requested.data['footprint_map'] == [[pytest.approx(0.8), pytest.approx(-0.2)],
                                               [pytest.approx(1.2), pytest.approx(0.2)]]
    node._tick()
    created = Event.from_json(events.messages[-1].data)
    assert created.kind == 'obstacle_created' and created.data['success'] is True
    deliver_state(node, S.COMPLETED)
    node._tick()
    assert node.done
    node.destroy_node()


ON_DRONE_ARGS = ['-p', 'obstacles.names:=[box]', '-p', 'obstacles.x:=[0.1]',
                 '-p', 'obstacles.y:=[0.0]', '-p', 'obstacles.size_x:=[0.4]',
                 '-p', 'obstacles.size_y:=[0.4]', '-p', 'obstacles.height:=[4.0]',
                 '-p', 'obstacles.trigger:=[start]', '-p', 'obstacles.trigger_leg:=[1]',
                 '-p', 'obstacles.trigger_delay:=[0.0]',
                 '-p', 'obstacles.relative_to_drone:=[true]']


@pytest.mark.parametrize('extra_args', [ON_DRONE_ARGS], indirect=True)
def test_obstacle_placer_postpones_a_box_on_the_drone(extra_args):
    node = ObstaclePlacerNode()
    node._event_publisher = events = Capture()
    node._tick()  # no TF map -> world yet: nothing happens
    place_drone(node)
    node._tick()  # no drone pose yet: a relative obstacle waits
    node._on_odometry(Odometry())  # box 0.1 m from the drone centre: never on the drone
    node._tick()
    node._tick()
    kinds = [Event.from_json(message.data).kind for message in events.messages]
    assert kinds == ['obstacle_postponed']
    assert node.schedule.pending == ['box']
    node.destroy_node()


@pytest.mark.parametrize('extra_args', [RELAY_ARGS], indirect=True)
def test_sensor_relay_forwards_until_the_dropout(extra_args):
    node = SensorRelayNode()
    node._event_publisher = events = Capture()
    published = Capture()
    forward = node._forwarder(node.switches[0], published)
    node._tick()
    forward(LaserScan())
    assert len(published.messages) == 1
    deliver_state(node, S.FOLLOWING_PATH)
    mission_event(node, 'waypoint_reached', index=0)
    node._tick()
    forward(LaserScan())
    assert len(published.messages) == 1
    assert Event.from_json(events.messages[-1].data).kind == 'sensor_dropout'
    deliver_state(node, S.FAILED)
    node._tick()
    assert node.done
    node.destroy_node()
