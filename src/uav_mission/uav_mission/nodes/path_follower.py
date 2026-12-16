"""path_follower node: turns the planned path into velocity commands for ArduPilot (table 1).

The only publisher of the velocity command topic. Commands are sent only while the mission
is between takeoff and landing; in hold states a zero horizontal velocity is sent (8.3), and
nothing at all during takeoff, landing and after the mission (NFR-4).
"""

from typing import Optional

from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Path
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

from .node_support import LATCHED_QOS, MissionNode, RELIABLE_QOS, run_node
from ..core.follower_logic import (
    altitude_hold_speed, follower_mode, FollowerMode, GroundHeightTracker,
    PathTrackingController, to_command_frame)
from ..core.lidar_analysis import LidarScan
from ..core.mission_messages import Event
from ..core.mission_state_machine import MissionState


class PathFollowerNode(MissionNode):
    """Converts messages and calls core.follower_logic."""

    def __init__(self) -> None:
        super().__init__('path_follower')
        config = self.config
        self.tracker = PathTrackingController(config.following, config.obstacle_detection)
        self.ground = GroundHeightTracker()
        self._scan: Optional[LidarScan] = None
        self._scan_frame = ''
        self._pending_path = None
        self._blocked = False
        self._mode = FollowerMode.SILENT
        self._command_publisher = self.create_publisher(
            TwistStamped, self.topic('velocity_command'), 10)
        self._event_publisher = self.create_publisher(String, self.topic('follower_events'),
                                                      RELIABLE_QOS)
        self.create_subscription(Path, self.topic('planned_path'), self._on_path, LATCHED_QOS)
        self.create_subscription(LaserScan, self.topic('scan'), self._on_scan,
                                 qos_profile_sensor_data)
        self.subscribe_mission_state(self._on_state_change)
        self.create_timer(1.0 / config.rates.control, self._tick)

    def _on_path(self, message: Path) -> None:
        points = [(pose.pose.position.x, pose.pose.position.y) for pose in message.poses]
        if points:
            self.tracker.set_path(points)
            self._blocked = False

    def _on_scan(self, message: LaserScan) -> None:
        self._scan = LidarScan.from_laser_scan(message)
        self._scan_frame = message.header.frame_id

    def _on_state_change(self, state: MissionState) -> None:
        mode = follower_mode(state)
        if mode is not FollowerMode.TRACK:
            # A path belongs to one FOLLOWING_PATH episode; replanning brings a new one.
            self.tracker.clear()
        if self._mode is not FollowerMode.SILENT and mode is not FollowerMode.TRACK:
            self._send_hold()  # stop at once, do not wait for the next tick
        self._mode = mode

    def _tick(self) -> None:
        if self.finish_if_mission_over():
            return
        pose = self.drone_pose()
        self.ground.update(self.mission_state, None if pose is None else pose.z)
        if self._mode is FollowerMode.TRACK:
            self._track()
        elif self._mode is FollowerMode.HOLD:
            self._send_hold()

    def _track(self) -> None:
        pose = self.drone_pose()
        if pose is None or not self.tracker.has_path:
            self._send_hold()
            return
        frames = self.config.frames
        sensor = self.lookup_pose(frames.map, self._scan_frame or frames.base_link)
        sensor_yaw = pose.yaw if sensor is None else sensor.yaw
        step = self.tracker.step(pose.position, self._scan, sensor_yaw)
        if step.blocked:
            if not self._blocked:
                self._blocked = True
                self.publish_event(self._event_publisher, Event(
                    'obstacle_ahead', self.now_seconds(),
                    {'distance': step.obstacle_distance, 'position': list(pose.position)}))
                self.get_logger().warn(f'Obstacle ahead at {step.obstacle_distance} m, stop')
            self._send_hold()
            return
        self._send(step.vx, step.vy, pose.z)

    def _send_hold(self) -> None:
        pose = self.drone_pose()
        self._send(0.0, 0.0, None if pose is None else pose.z)

    def _send(self, vx: float, vy: float, altitude: Optional[float]) -> None:
        """Rotate into the command frame, add the altitude hold, publish."""
        frames = self.config.frames
        flight = self.config.flight
        reference = self.lookup_pose(frames.command_reference, frames.map)
        if reference is not None:
            vx, vy = to_command_frame((vx, vy), reference.yaw)
        elif vx or vy:
            vx = vy = 0.0  # without the frame relation a direction cannot be trusted
        vz = 0.0
        if altitude is not None and self.ground.ground_height is not None:
            vz = altitude_hold_speed(altitude, self.ground.ground_height + flight.takeoff_altitude,
                                     flight.altitude_hold_gain, flight.max_vertical_speed)
        message = TwistStamped()
        message.header.frame_id = frames.command_frame_id
        message.header.stamp = self.get_clock().now().to_msg()
        message.twist.linear.x = vx
        message.twist.linear.y = vy
        message.twist.linear.z = vz
        self._command_publisher.publish(message)

    def on_shutdown(self) -> None:
        if self._mode is not FollowerMode.SILENT:
            self._send(0.0, 0.0, None)  # never leave ArduPilot with a moving command


def main(args=None) -> None:
    """Entry point."""
    run_node(PathFollowerNode, args)
