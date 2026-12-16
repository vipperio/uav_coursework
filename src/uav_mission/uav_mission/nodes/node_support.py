"""Shared ROS 2 plumbing of the nodes: parameters, QoS, TF poses, time, life cycle."""

from typing import Any, Callable, Dict, Optional, Tuple, Type

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from std_msgs.msg import String
import tf2_ros

from ..core.frames import Pose3D, pose_from_transform_message
from ..core.mission_config import (
    MissionConfig, mission_config_from_parameters, unflatten_parameters)
from ..core.mission_messages import Event
from ..core.mission_state_machine import MissionState, TERMINAL_STATES

NANOSECONDS = 1e-9
IGNORED_PARAMETERS = ('use_sim_time',)

# Mission state: late joiners must get the current state.
LATCHED_QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
# Events and reports must not be lost.
RELIABLE_QOS = QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE)
# Scenario events (obstacles, dropouts) may happen before the logger has connected: the
# publisher keeps them for late subscribers.
HISTORY_QOS = QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
# Cartographer publishes /map as transient local.
MAP_QOS = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)


class MissionNode(Node):
    """Node with the mission configuration loaded and the common helpers.

    Parameters come from config/mission.yaml and the scenario file (all declared
    automatically); they are validated by core.mission_config.
    """

    def __init__(self, name: str) -> None:
        super().__init__(name, automatically_declare_parameters_from_overrides=True)
        self.flat_parameters = self._read_parameters()
        self.config: MissionConfig = mission_config_from_parameters(
            unflatten_parameters(self.flat_parameters))
        self.done = False
        self.mission_state: Optional[MissionState] = None
        self._terminal_since: Optional[float] = None
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

    def _read_parameters(self) -> Dict[str, Any]:
        return {name: parameter.value
                for name, parameter in self.get_parameters_by_prefix('').items()
                if name not in IGNORED_PARAMETERS}

    def topic(self, key: str) -> str:
        """Topic name from the configuration."""
        return self.config.topics[key]

    def now_seconds(self) -> float:
        """Simulation time in seconds (0.0 until the first /clock message)."""
        return self.get_clock().now().nanoseconds * NANOSECONDS

    def lookup_pose(self, target: str, source: str,
                    max_age: Optional[float] = None) -> Optional[Pose3D]:
        """Pose of frame source in frame target from TF, or None if unavailable or too old."""
        try:
            stamped = self.tf_buffer.lookup_transform(target, source, Time())
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException,
                tf2_ros.ExtrapolationException):
            return None
        if max_age is not None:
            stamp = stamped.header.stamp.sec + stamped.header.stamp.nanosec * NANOSECONDS
            if self.now_seconds() - stamp > max_age:
                return None
        return pose_from_transform_message(stamped.transform)

    def drone_pose(self) -> Optional[Pose3D]:
        """base_link in the planning frame (TF map -> base_link); z is the height of base_link
        in the height reference frame, because the SLAM map is planar."""
        frames = self.config.frames
        max_age = self.config.data_freshness['tf']
        planar = self.lookup_pose(frames.map, frames.base_link, max_age)
        height = self.lookup_pose(frames.height_reference, frames.base_link, max_age)
        if planar is None or height is None:
            return None
        return Pose3D(planar.x, planar.y, height.z, planar.yaw)

    def subscribe_mission_state(self, on_change: Optional[Callable[[MissionState], None]] = None
                                ) -> None:
        """Track the mission state; after a terminal state the node finishes (NFR-4)."""
        def callback(message: String) -> None:
            state = MissionState(message.data)
            changed = state is not self.mission_state
            self.mission_state = state
            if changed and on_change is not None:
                on_change(state)
        self.create_subscription(String, self.topic('mission_state'), callback, LATCHED_QOS)

    def finish_if_mission_over(self) -> bool:
        """Set done finish_delay seconds after a terminal state; True once done."""
        if self.mission_state not in TERMINAL_STATES:
            return False
        now = self.now_seconds()
        if self._terminal_since is None:
            self._terminal_since = now
        if now - self._terminal_since >= self.config.logging.finish_delay:
            self.done = True
        return self.done

    def publish_event(self, publisher, event: Event) -> None:
        """Send an event as JSON in std_msgs/String."""
        publisher.publish(String(data=event.to_json()))

    def on_shutdown(self) -> None:
        """Hook for last actions before the node is destroyed."""


def run_node(node_class: Type[MissionNode], args: Optional[Tuple[str, ...]] = None) -> None:
    """Spin until the node is done or ROS shuts down, then clean up."""
    rclpy.init(args=args)
    node = None
    try:
        node = node_class()
        while rclpy.ok() and not node.done:
            try:
                rclpy.spin_once(node, timeout_sec=0.1)
            except RuntimeError:
                if rclpy.ok():
                    raise
                # The context was shut down (Ctrl+C, launch shutdown) while a message was
                # being taken; this is the normal end of the node.
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            if node is not None:
                node.on_shutdown()
                node.destroy_node()
        except (KeyboardInterrupt, ExternalShutdownException):
            pass  # a repeated Ctrl+C during cleanup; the process exits anyway
        if rclpy.ok():
            rclpy.shutdown()
