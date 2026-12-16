"""safety_monitor node: freshness of odometry, LiDAR, map, TF and vehicle status, and the
critical distance to obstacles (table 1, FR-12, 8.5). Decisions: core.safety_logic."""

from typing import Optional

from ardupilot_msgs.msg import Status
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

from .node_support import MAP_QOS, MissionNode, RELIABLE_QOS, run_node
from ..core.lidar_analysis import LidarScan, minimum_valid_distance
from ..core.mission_state_machine import AIRBORNE_STATES
from ..core.safety_logic import SafetyMonitorLogic


class SafetyMonitorNode(MissionNode):
    """Marks data sources as received and publishes the status and edge events."""

    def __init__(self) -> None:
        super().__init__('safety_monitor')
        config = self.config
        self.logic = SafetyMonitorLogic(config.data_freshness,
                                        config.obstacle_detection.critical_distance)
        self._min_distance: Optional[float] = None
        self._status_publisher = self.create_publisher(String, self.topic('safety_status'),
                                                       RELIABLE_QOS)
        self._event_publisher = self.create_publisher(String, self.topic('safety_events'),
                                                      RELIABLE_QOS)
        self.create_subscription(Odometry, self.topic('odometry'),
                                 lambda message: self._mark('odometry'), 10)
        self.create_subscription(LaserScan, self.topic('scan'), self._on_scan,
                                 qos_profile_sensor_data)
        self.create_subscription(OccupancyGrid, self.topic('map'),
                                 lambda message: self._mark('map'), MAP_QOS)
        self.create_subscription(Status, self.topic('vehicle_status'),
                                 lambda message: self._mark('vehicle_status'), 10)
        self.subscribe_mission_state()
        self.create_timer(1.0 / config.rates.safety, self._tick)

    def _mark(self, source: str) -> None:
        now = self.now_seconds()
        if now > 0.0:
            self.logic.mark_received(source, now)

    def _on_scan(self, message: LaserScan) -> None:
        self._mark('scan')
        self._min_distance = minimum_valid_distance(LidarScan.from_laser_scan(message))

    def _tick(self) -> None:
        if self.finish_if_mission_over():
            return
        now = self.now_seconds()
        if now <= 0.0:
            return
        if self.drone_pose() is not None:
            self.logic.mark_received('tf', now)
        airborne = self.mission_state in AIRBORNE_STATES
        status, events = self.logic.evaluate(now, self._min_distance, airborne)
        self.publish_event(self._status_publisher, status.to_event(now))
        for event in events:
            self.publish_event(self._event_publisher, event)
            self.get_logger().warn(f'{event.kind}: {event.data}')


def main(args=None) -> None:
    """Entry point."""
    run_node(SafetyMonitorNode, args)
