"""Fixtures for node tests: real rclpy nodes in an isolated DDS domain, no simulator.

Skipped when ROS 2 or ardupilot_msgs are not available (environment not sourced).
"""

import os

import pytest

# A private DDS domain: the tests must never talk to a running simulation.
os.environ['ROS_DOMAIN_ID'] = '87'

rclpy = pytest.importorskip('rclpy')
pytest.importorskip('ardupilot_msgs.msg')

from geometry_msgs.msg import TransformStamped  # noqa: E402

PACKAGE_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
MISSION_YAML = os.path.join(PACKAGE_ROOT, 'config', 'mission.yaml')


class Capture:
    """Stands in for a publisher and keeps the published messages."""

    def __init__(self):
        self.messages = []

    def publish(self, message):
        self.messages.append(message)


@pytest.fixture
def ros_context(tmp_path):
    """rclpy initialised with the repository parameters plus test overrides."""
    rclpy.init(args=['--ros-args', '--params-file', MISSION_YAML,
                     '-p', f'logging.output_root:={tmp_path}',
                     '-p', 'logging.finish_delay:=0.0'])
    yield tmp_path
    rclpy.shutdown()


def set_transform(node, parent, child, x=0.0, y=0.0, z=0.0, stamp=None):
    """Insert a transform (stamped now unless given) into the node's TF buffer."""
    transform = TransformStamped()
    transform.header.frame_id = parent
    transform.header.stamp = stamp or node.get_clock().now().to_msg()
    transform.child_frame_id = child
    transform.transform.translation.x = x
    transform.transform.translation.y = y
    transform.transform.translation.z = z
    transform.transform.rotation.w = 1.0
    node.tf_buffer.set_transform(transform, 'test')


def place_drone(node, x=0.0, y=0.0, height=2.2):
    """map -> odom -> base_link -> base_scan with the drone at (x, y) in map.

    One stamp for the whole chain, otherwise tf2 would have to extrapolate."""
    stamp = node.get_clock().now().to_msg()
    set_transform(node, 'map', 'odom', -8.4, -1.8, stamp=stamp)
    set_transform(node, 'odom', 'base_link', x + 8.4, y + 1.8, height, stamp=stamp)
    set_transform(node, 'base_link', 'base_scan', 0.0, 0.0, 0.075, stamp=stamp)
