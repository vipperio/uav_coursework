"""planner node: plans the path to the requested checkpoint on the SLAM map (table 1).

Requests arrive as geometry_msgs/PoseStamped on the goal topic (the stamp identifies the
request); the path goes out as nav_msgs/Path and the report as JSON. While the mission is
following a path, the rest of it is re-checked on every new map and scan (FR-9).
"""

from typing import List, Optional, Tuple

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

from .node_support import LATCHED_QOS, MAP_QOS, MissionNode, RELIABLE_QOS, run_node
from ..core.frames import Point2D
from ..core.grid_map import GridMap
from ..core.lidar_analysis import LidarScan, scan_points_in_frame
from ..core.mission_controller import NANOSECONDS_PER_SECOND
from ..core.mission_messages import PlanReport, PLAN_STATUS_FAILED
from ..core.mission_state_machine import MissionState
from ..core.planning_pipeline import blocked_path_report, PlanningPipeline, PlanningSettings


class PlannerNode(MissionNode):
    """Converts messages and calls core.planning_pipeline."""

    def __init__(self) -> None:
        super().__init__('planner')
        config = self.config
        self.pipeline = PlanningPipeline(PlanningSettings(
            config.planner, config.map, config.smoothing, config.start_search_radius,
            config.metrics.min_turn_angle, config.goal_search_radius))
        self._grid_map: Optional[GridMap] = None
        self._scan: Optional[LaserScan] = None
        self._path: Tuple[Point2D, ...] = ()
        self._goal: Optional[Point2D] = None
        self._path_request_id = 0
        self._path_reported_blocked = False
        self._path_publisher = self.create_publisher(Path, self.topic('planned_path'),
                                                     LATCHED_QOS)
        self._report_publisher = self.create_publisher(String, self.topic('plan_reports'),
                                                       RELIABLE_QOS)
        self.create_subscription(OccupancyGrid, self.topic('map'), self._on_map, MAP_QOS)
        self.create_subscription(LaserScan, self.topic('scan'), self._on_scan,
                                 qos_profile_sensor_data)
        self.create_subscription(PoseStamped, self.topic('mission_goal'), self._on_goal,
                                 RELIABLE_QOS)
        self.subscribe_mission_state()
        self.create_timer(config.replanning.path_check_period, self._check_current_path)
        self.create_timer(1.0 / config.rates.control, self.finish_if_mission_over)

    def _on_map(self, message: OccupancyGrid) -> None:
        try:
            self._grid_map = GridMap.from_occupancy_grid(message,
                                                         self.config.map.occupied_threshold)
        except ValueError as error:
            self.get_logger().error(f'Map rejected: {error}')

    def _on_scan(self, message: LaserScan) -> None:
        self._scan = message

    def _obstacle_points(self) -> List[Point2D]:
        """Fresh LiDAR returns in the planning frame (empty without scan or TF)."""
        settings = self.config.map
        if not settings.scan_overlay_enabled or self._scan is None:
            return []
        sensor = self.lookup_pose(self.config.frames.map, self._scan.header.frame_id,
                                  self.config.data_freshness['tf'])
        if sensor is None:
            return []
        return scan_points_in_frame(LidarScan.from_laser_scan(self._scan), sensor.planar,
                                    settings.scan_overlay_max_range)

    def _on_goal(self, message: PoseStamped) -> None:
        request_id = (message.header.stamp.sec * NANOSECONDS_PER_SECOND
                      + message.header.stamp.nanosec)
        goal = (message.pose.position.x, message.pose.position.y)
        pose = self.drone_pose()
        if self._grid_map is None or pose is None:
            reason = 'no map yet' if self._grid_map is None else 'no drone pose (TF)'
            self._publish_report(PlanReport(request_id, PLAN_STATUS_FAILED, False,
                                            None if pose is None else pose.position, goal,
                                            failure_reason=reason))
            return
        outcome = self.pipeline.plan(self._grid_map, self._obstacle_points(), pose.position,
                                     goal, request_id)
        if outcome.report.success:
            self._path = outcome.path
            self._goal = goal
            self._path_request_id = request_id
            self._path_reported_blocked = False
            self._publish_path(outcome.path)
        self._publish_report(outcome.report)
        report = outcome.report
        self.get_logger().info(
            f'Plan to ({goal[0]:.2f}, {goal[1]:.2f}): {report.status}, '
            f'{report.path_length_m:.2f} m, {report.expanded_cells} cells, '
            f'{report.planning_time_ms:.1f} ms {report.failure_reason}')

    def _check_current_path(self) -> None:
        """Re-validate the rest of the path on the newest map and scan (8.4, step 1)."""
        if (self.mission_state is not MissionState.FOLLOWING_PATH or not self._path
                or self._path_reported_blocked or self._grid_map is None):
            return
        pose = self.drone_pose()
        if pose is None:
            return
        result = self.pipeline.check_path(self._grid_map, self._obstacle_points(), self._path,
                                          pose.position)
        if not result.is_valid:
            self._path_reported_blocked = True
            report = blocked_path_report(self._path_request_id, pose.position, self._goal,
                                         result)
            self._publish_report(report)
            self.get_logger().warn(f'Current path blocked: {report.failure_reason}')

    def _publish_path(self, points) -> None:
        message = Path()
        message.header.frame_id = self.config.frames.map
        message.header.stamp = self.get_clock().now().to_msg()
        for x, y in points:
            pose = PoseStamped()
            pose.header = message.header
            pose.pose.position.x = x
            pose.pose.position.y = y
            pose.pose.orientation.w = 1.0
            message.poses.append(pose)
        self._path_publisher.publish(message)

    def _publish_report(self, report: PlanReport) -> None:
        self._report_publisher.publish(String(data=report.to_json()))


def main(args=None) -> None:
    """Entry point."""
    run_node(PlannerNode, args)
