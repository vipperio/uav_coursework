"""mission_logger node: journal of events and telemetry, table 7 report per run (FR-13).

Writes <output_root>/<scenario>/<start time>/{metrics.json, telemetry.csv, events.jsonl,
paths.json, map.pgm, map.yaml} when the mission ends (or the node is stopped).
Aggregation: core.mission_logbook.
"""

from datetime import datetime
import os

from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

from .node_support import (
    HISTORY_QOS, LATCHED_QOS, MAP_QOS, MissionNode, RELIABLE_QOS, run_node)
from ..core.frames import pose_from_pose_message
from ..core.grid_map import GridMap
from ..core.lidar_analysis import LidarScan, minimum_valid_distance
from ..core.mission_logbook import MissionLogbook, run_directory, RunWriter
from ..core.mission_messages import Event, PlanReport
from ..core.mission_state_machine import MissionState

RUN_DIRECTORY_TIME_FORMAT = '%Y%m%d_%H%M%S'


class MissionLoggerNode(MissionNode):
    """Feeds the logbook and writes the run files at the end."""

    def __init__(self) -> None:
        super().__init__('mission_logger')
        config = self.config
        self.logbook = MissionLogbook(config.scenario.name, config.metrics.min_travel_step,
                                      self.flat_parameters)
        root = os.path.abspath(config.logging.output_root)
        started = datetime.now().strftime(RUN_DIRECTORY_TIME_FORMAT)
        self.writer = RunWriter(run_directory(root, config.scenario.name, started))
        self._written = False
        for key, source, qos in (('mission_events', 'mission', RELIABLE_QOS),
                                 ('safety_events', 'safety', RELIABLE_QOS),
                                 ('follower_events', 'path_follower', RELIABLE_QOS),
                                 ('scenario_events', 'scenario', HISTORY_QOS)):
            self.create_subscription(String, self.topic(key), self._event_callback(source),
                                     qos)
        self.create_subscription(String, self.topic('plan_reports'), self._on_plan_report,
                                 RELIABLE_QOS)
        self.create_subscription(Odometry, self.topic('odometry'), self._on_odometry, 10)
        self.create_subscription(Path, self.topic('planned_path'), self._on_path, LATCHED_QOS)
        self.create_subscription(OccupancyGrid, self.topic('map'), self._on_map, MAP_QOS)
        self.create_subscription(LaserScan, self.topic('scan'), self._on_scan,
                                 qos_profile_sensor_data)
        self.create_subscription(TwistStamped, self.topic('velocity_command'),
                                 self._on_command, 10)
        self.subscribe_mission_state(self._on_state)
        self.create_timer(1.0 / config.rates.telemetry, self._tick)
        self._directory_publisher = self.create_publisher(
            String, self.topic('run_directory'), LATCHED_QOS)
        self._directory_publisher.publish(String(data=self.writer.directory))
        self.get_logger().info(f'Run directory: {self.writer.directory}')

    def _event_callback(self, source: str):
        def callback(message: String) -> None:
            self.logbook.on_event(source, Event.from_json(message.data))
        return callback

    def _on_plan_report(self, message: String) -> None:
        self.logbook.on_plan_report(PlanReport.from_json(message.data), self.now_seconds())

    def _on_path(self, message: Path) -> None:
        points = [(pose.pose.position.x, pose.pose.position.y) for pose in message.poses]
        self.logbook.on_path(points, self.now_seconds())

    def _on_map(self, message: OccupancyGrid) -> None:
        try:
            grid_map = GridMap.from_occupancy_grid(message, self.config.map.occupied_threshold)
        except ValueError:
            return  # rotated map: the planner reports it
        self.logbook.on_map(grid_map, self.now_seconds())

    def _on_odometry(self, message: Odometry) -> None:
        self.logbook.on_odometry(pose_from_pose_message(message.pose.pose))

    def _on_scan(self, message: LaserScan) -> None:
        self.logbook.on_scan_min(minimum_valid_distance(LidarScan.from_laser_scan(message)))

    def _on_command(self, message: TwistStamped) -> None:
        linear = message.twist.linear
        self.logbook.on_command(linear.x, linear.y, linear.z, self.now_seconds())

    def _on_state(self, state: MissionState) -> None:
        self.logbook.on_state(state.value)

    def _tick(self) -> None:
        now = self.now_seconds()
        if now <= 0.0:
            return
        pose = self.drone_pose()
        if pose is not None:
            self.logbook.on_pose(pose)
        self.logbook.add_telemetry_row(now)
        if self.finish_if_mission_over():
            self._write()

    def _write(self) -> None:
        """Write the journal once. Marked as written only after all files are complete, so
        a write interrupted by the launch shutdown (SIGINT) is repeated in on_shutdown."""
        if self._written:
            return
        paths = self.writer.write(self.logbook)
        self._written = True
        self.get_logger().info(f'Run journal written: {paths}')

    def on_shutdown(self) -> None:
        self._write()


def main(args=None) -> None:
    """Entry point."""
    run_node(MissionLoggerNode, args)
