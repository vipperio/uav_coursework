"""demo_visualizer node: RViz layers for the demonstration video (scripts/demo_t4.sh).

Not part of the mission and not started by mission.launch.py. It listens to the topics of
a run and publishes, in the planning frame:
  /demo/margin_map  nav_msgs/OccupancyGrid  zone closer than the safety margin (the grid the
                    planner validates paths against: SLAM map + fresh scan, inflated)
  /demo/markers     visualization_msgs/MarkerArray  first path of each leg (blue), replanned
                    paths (orange), checkpoints with the tolerance circle, the scenario
                    obstacle, the drone, LiDAR returns (drawn here because the LaserScan
                    display of RViz can hang the whole window while it waits for TF)
  /demo/trajectory  nav_msgs/Path  flown track
It keeps running after the mission has ended, so the final picture stays on screen.
"""

import math
from typing import List, Optional, Tuple

from geometry_msgs.msg import Point, PoseStamped
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import ColorRGBA, String
from visualization_msgs.msg import Marker, MarkerArray

from .node_support import HISTORY_QOS, LATCHED_QOS, MAP_QOS, MissionNode, RELIABLE_QOS, run_node
from ..core.demo_view import (
    margin_layer, mission_targets, obstacle_footprint, PathHistory, Trajectory)
from ..core.frames import Point2D
from ..core.grid_map import GridMap
from ..core.lidar_analysis import LidarScan, scan_points_in_frame
from ..core.mission_messages import Event
from ..core.planning_pipeline import PlanningPipeline, PlanningSettings

MARGIN_TOPIC = '/demo/margin_map'
MARKERS_TOPIC = '/demo/markers'
TRAJECTORY_TOPIC = '/demo/trajectory'
UPDATE_PERIOD_S = 0.5          # simulation seconds between redraws
TRACK_PERIOD_S = 0.2           # simulation seconds between track samples
FLIGHT_HEIGHT_M = 0.05         # markers drawn just above the map plane
CIRCLE_SEGMENTS = 32
FIRST_PATH_COLOR = (0.12, 0.47, 0.71, 0.9)
REPLAN_COLOR = (1.0, 0.5, 0.05, 1.0)
TARGET_COLOR = (1.0, 0.5, 0.05, 1.0)
OBSTACLE_COLOR = (0.84, 0.15, 0.16, 0.8)
DRONE_COLOR = (0.17, 0.63, 0.17, 1.0)
LIDAR_COLOR = (0.84, 0.15, 0.16, 1.0)
LIDAR_POINT_M = 0.05
TEXT_COLOR = (0.1, 0.1, 0.1, 1.0)


def _color(rgba) -> ColorRGBA:
    return ColorRGBA(r=rgba[0], g=rgba[1], b=rgba[2], a=rgba[3])


def _point(x: float, y: float, z: float = FLIGHT_HEIGHT_M) -> Point:
    return Point(x=float(x), y=float(y), z=float(z))


class DemoVisualizerNode(MissionNode):
    """Collects the run data and redraws the RViz layers."""

    def __init__(self) -> None:
        super().__init__('demo_visualizer')
        config = self.config
        self.pipeline = PlanningPipeline(PlanningSettings(
            config.planner, config.map, config.smoothing, config.start_search_radius,
            config.metrics.min_turn_angle, config.goal_search_radius))
        self._map_message: Optional[OccupancyGrid] = None
        self._grid_map: Optional[GridMap] = None
        self._scan: Optional[LaserScan] = None
        self._paths = PathHistory()
        self._track = Trajectory(config.metrics.min_travel_step)
        self._targets: Tuple[Point2D, ...] = ()
        self._obstacles: List[Tuple[str, Point2D, Point2D]] = []
        self._margin_publisher = self.create_publisher(OccupancyGrid, MARGIN_TOPIC,
                                                       LATCHED_QOS)
        self._marker_publisher = self.create_publisher(MarkerArray, MARKERS_TOPIC,
                                                       LATCHED_QOS)
        self._track_publisher = self.create_publisher(Path, TRAJECTORY_TOPIC, LATCHED_QOS)
        self.create_subscription(OccupancyGrid, self.topic('map'), self._on_map, MAP_QOS)
        self.create_subscription(LaserScan, self.topic('scan'), self._on_scan,
                                 qos_profile_sensor_data)
        self.create_subscription(Path, self.topic('planned_path'), self._on_path, LATCHED_QOS)
        self.create_subscription(String, self.topic('mission_events'), self._on_mission_event,
                                 RELIABLE_QOS)
        self.create_subscription(String, self.topic('scenario_events'),
                                 self._on_scenario_event, HISTORY_QOS)
        self.create_timer(UPDATE_PERIOD_S, self._redraw)
        self.create_timer(TRACK_PERIOD_S, self._sample_track)

    # ------------------------------------------------------------------ inputs
    def _on_map(self, message: OccupancyGrid) -> None:
        try:
            self._grid_map = GridMap.from_occupancy_grid(message,
                                                         self.config.map.occupied_threshold)
            self._map_message = message
        except ValueError as error:
            self.get_logger().error(f'Map rejected: {error}')

    def _on_scan(self, message: LaserScan) -> None:
        self._scan = message

    def _on_path(self, message: Path) -> None:
        points = [(pose.pose.position.x, pose.pose.position.y) for pose in message.poses]
        self._paths.add(points)

    def _on_mission_event(self, message: String) -> None:
        targets = mission_targets(self._parse(message))
        if targets is not None:
            self._targets = targets
            self._paths.clear()
            self._track.clear()
            self._obstacles.clear()

    def _on_scenario_event(self, message: String) -> None:
        footprint = obstacle_footprint(self._parse(message))
        if footprint is not None:
            self._obstacles.append(footprint)

    def _parse(self, message: String) -> Event:
        try:
            return Event.from_json(message.data)
        except ValueError:
            return Event('unknown', 0.0)

    def _sample_track(self) -> None:
        pose = self.drone_pose()
        if pose is not None:
            self._track.add(pose.position)

    def _obstacle_points(self) -> List[Point2D]:
        """Fresh LiDAR returns in the planning frame, as the planner overlays them."""
        settings = self.config.map
        if not settings.scan_overlay_enabled:
            return []
        return self._scan_points(settings.scan_overlay_max_range)

    def _scan_points(self, max_range: float) -> List[Point2D]:
        """Returns of the last scan up to max_range in the planning frame."""
        if self._scan is None:
            return []
        sensor = self.lookup_pose(self.config.frames.map, self._scan.header.frame_id,
                                  self.config.data_freshness['tf'])
        if sensor is None:
            return []
        return scan_points_in_frame(LidarScan.from_laser_scan(self._scan), sensor.planar,
                                    max_range)

    # ------------------------------------------------------------------ outputs
    def _redraw(self) -> None:
        stamp = self.get_clock().now().to_msg()
        frame = self.config.frames.map
        if self._grid_map is not None:
            values = margin_layer(self.pipeline, self._grid_map, self._obstacle_points())
            margin = OccupancyGrid()
            margin.header.frame_id = frame
            margin.header.stamp = stamp
            margin.info = self._map_message.info
            margin.data = values.tolist()
            self._margin_publisher.publish(margin)
        track = Path()
        track.header.frame_id = frame
        track.header.stamp = stamp
        for x, y in self._track.points:
            pose = PoseStamped()
            pose.header = track.header
            pose.pose.position = _point(x, y)
            pose.pose.orientation.w = 1.0
            track.poses.append(pose)
        self._track_publisher.publish(track)
        self._marker_publisher.publish(self._markers(frame, stamp))

    def _markers(self, frame: str, stamp) -> MarkerArray:
        markers = [Marker(action=Marker.DELETEALL)]

        def marker(namespace: str, identifier: int, kind: int, color) -> Marker:
            item = Marker()
            item.header.frame_id = frame
            item.header.stamp = stamp
            item.ns = namespace
            item.id = identifier
            item.type = kind
            item.action = Marker.ADD
            item.pose.orientation.w = 1.0
            item.color = _color(color)
            markers.append(item)
            return item

        for index, (path, is_replan) in enumerate(self._paths.paths):
            line = marker('replanned_paths' if is_replan else 'first_paths', index,
                          Marker.LINE_STRIP, REPLAN_COLOR if is_replan else FIRST_PATH_COLOR)
            line.scale.x = 0.06 if is_replan else 0.04
            line.points = [_point(x, y) for x, y in path]
        tolerance = self.config.waypoint.acceptance_tolerance
        for index, (x, y) in enumerate(self._targets):
            dot = marker('checkpoints', index, Marker.SPHERE, TARGET_COLOR)
            dot.pose.position = _point(x, y)
            dot.scale.x = dot.scale.y = dot.scale.z = 0.12
            circle = marker('tolerance', index, Marker.LINE_STRIP, TARGET_COLOR)
            circle.scale.x = 0.02
            circle.points = [_point(x + tolerance * math.cos(angle),
                                    y + tolerance * math.sin(angle))
                             for angle in (2.0 * math.pi * step / CIRCLE_SEGMENTS
                                           for step in range(CIRCLE_SEGMENTS + 1))]
            label = marker('labels', index, Marker.TEXT_VIEW_FACING, TEXT_COLOR)
            label.pose.position = _point(x + 0.25, y + 0.25, 0.3)
            label.scale.z = 0.3
            label.text = f'P{index + 1}'
        for index, (name, corner_a, corner_b) in enumerate(self._obstacles):
            box = marker('obstacles', index, Marker.CUBE, OBSTACLE_COLOR)
            box.pose.position = _point((corner_a[0] + corner_b[0]) / 2.0,
                                       (corner_a[1] + corner_b[1]) / 2.0, 0.25)
            box.scale.x = abs(corner_b[0] - corner_a[0])
            box.scale.y = abs(corner_b[1] - corner_a[1])
            box.scale.z = 0.5
            box.text = name
        returns = self._scan_points(self._scan.range_max) if self._scan is not None else []
        if returns:
            cloud = marker('lidar', 0, Marker.CUBE_LIST, LIDAR_COLOR)
            cloud.scale.x = cloud.scale.y = cloud.scale.z = LIDAR_POINT_M
            cloud.points = [_point(x, y) for x, y in returns]
        pose = self.drone_pose()
        if pose is not None:
            arrow = marker('drone', 0, Marker.ARROW, DRONE_COLOR)
            arrow.pose.position = _point(pose.x, pose.y, 0.3)
            arrow.pose.orientation.z = math.sin(pose.yaw / 2.0)
            arrow.pose.orientation.w = math.cos(pose.yaw / 2.0)
            arrow.scale.x, arrow.scale.y, arrow.scale.z = 0.5, 0.12, 0.12
            body = marker('drone', 1, Marker.CYLINDER, DRONE_COLOR)
            body.pose.position = _point(pose.x, pose.y, 0.3)
            body.scale.x = body.scale.y = 0.5
            body.scale.z = 0.05
        return MarkerArray(markers=markers)


def main(args=None) -> None:
    """Entry point."""
    run_node(DemoVisualizerNode, args)
