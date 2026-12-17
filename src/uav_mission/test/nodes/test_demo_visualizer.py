"""demo_visualizer wiring: RViz layers from map, scan, paths and events, without the simulator."""

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from std_msgs.msg import String
from visualization_msgs.msg import Marker

from conftest import Capture, place_drone
from uav_mission.core.mission_messages import Event
from uav_mission.nodes import demo_visualizer
from uav_mission.nodes.demo_visualizer import DemoVisualizerNode
from test_nodes import free_map, scan


def path_message(points):
    message = Path()
    message.header.frame_id = 'map'
    for x, y in points:
        pose = PoseStamped()
        pose.pose.position.x = x
        pose.pose.position.y = y
        message.poses.append(pose)
    return message


def event_message(kind, **data):
    return String(data=Event(kind, 1.0, data).to_json())


def namespaces(capture):
    return [marker.ns for marker in capture.messages[-1].markers
            if marker.action == Marker.ADD]


def test_demo_visualizer_draws_paths_targets_obstacles_and_track(ros_context):
    node = DemoVisualizerNode()
    node._margin_publisher = margins = Capture()
    node._marker_publisher = markers = Capture()
    node._track_publisher = tracks = Capture()

    node._redraw()  # nothing known yet: no margin layer, empty track, no drone
    assert margins.messages == [] and tracks.messages[-1].poses == []
    assert namespaces(markers) == []
    node._sample_track()  # no TF: no track sample

    rotated = free_map(node)
    rotated.info.origin.orientation.z = 0.7
    rotated.info.origin.orientation.w = 0.7
    node._on_map(rotated)
    assert node._grid_map is None
    node._on_map(free_map(node, wall_column=14))
    assert node._obstacle_points() == []  # no scan yet
    node._on_scan(scan(node, [1.0] * 8))
    assert node._obstacle_points() == []  # no TF for the sensor

    node._on_mission_event(event_message('mission_started', targets=[[1.0, 0.0], [2.0, 1.0]]))
    node._on_mission_event(event_message('state_changed'))  # ignored
    node._on_mission_event(String(data='not json'))  # ignored
    node._on_scenario_event(event_message('obstacle_requested', name='box',
                                          footprint_map=[[1.0, -0.5], [1.5, 0.5]]))
    node._on_scenario_event(event_message('obstacle_created'))  # ignored
    node._on_path(path_message([(0.0, 0.0), (1.0, 0.0)]))
    node._on_path(path_message([(0.3, 0.2), (0.6, 0.6), (1.0, 0.0)]))  # same goal: replan

    place_drone(node, 0.5, 0.1)
    assert len(node._obstacle_points()) == 8
    node._sample_track()
    node._redraw()

    margin = margins.messages[-1]
    assert margin.info.width == 20 and len(margin.data) == 400
    assert set(margin.data) <= {0, 70} and 70 in margin.data
    assert len(tracks.messages[-1].poses) == 1
    drawn = namespaces(markers)
    for name in ('first_paths', 'replanned_paths', 'checkpoints', 'tolerance', 'labels',
                 'obstacles', 'lidar', 'drone'):
        assert name in drawn
    cloud = next(m for m in markers.messages[-1].markers if m.ns == 'lidar')
    assert cloud.header.frame_id == 'map' and len(cloud.points) == 8
    labels = [m.text for m in markers.messages[-1].markers if m.ns == 'labels']
    assert labels == ['P1', 'P2']

    node._on_mission_event(event_message('mission_started', targets=[[3.0, 0.0]]))
    assert node._paths.paths == [] and node._obstacles == []  # a new run starts clean
    node.destroy_node()


def test_demo_visualizer_main_runs_the_node(monkeypatch):
    started = []
    monkeypatch.setattr(demo_visualizer, 'run_node',
                        lambda node_class, args: started.append((node_class, args)))
    demo_visualizer.main(['x'])
    assert started == [(DemoVisualizerNode, ['x'])]
