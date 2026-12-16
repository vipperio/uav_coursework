#!/usr/bin/env python3
"""Screenshots of the Gazebo window at chosen moments of a running mission.

Needs the Gazebo window (run_mission.sh ... --gui-software); run it next to the mission
(ROS environment sourced). At every moment the camera of the window is moved close to the
drone, looking at the drone and the scenario obstacle (if any) from above and from the
side, then the Screenshot plugin of the window saves a PNG which is moved to --out.

Moments (--at, several allowed):
  waypoint:K   the drone reached checkpoint K
  obstacle     the scenario obstacle was created
  stop         the first replanning stop after an obstacle (methodology 8.4)
  replanned    the drone follows the new path again after that stop (+ --delay s)
  time:T       T seconds of simulation time after the mission started

Usage: python3 scripts/gazebo_snapshots.py --prefix t4 --at obstacle stop replanned
           [--out experiments/figures] [--delay 3] [--offset DX DY DZ]
"""

import argparse
import glob
import json
import math
import os
import shutil
import subprocess
import time

from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SCREENSHOT_DIRECTORY = os.path.expanduser('~/.gz/gui/pictures')
SERVICE_TIMEOUT_MS = 5000
CAMERA_SETTLE_S = 2.5        # wall clock: the camera glides to the new pose
RELIABLE = QoSProfile(depth=50, reliability=ReliabilityPolicy.RELIABLE)
LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)


def look_at(camera, target):
    """Quaternion (x, y, z, w) of a camera at `camera` looking at `target` (x forward)."""
    dx, dy, dz = (t - c for t, c in zip(target, camera))
    yaw = math.atan2(dy, dx)
    pitch = -math.atan2(dz, math.hypot(dx, dy))  # positive pitch looks down
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    return (-sy * sp, cy * sp, sy * cp, cy * cp)


def gz_service(service, request_type, request):
    return subprocess.run(
        ['gz', 'service', '-s', service, '--reqtype', request_type,
         '--reptype', 'gz.msgs.Boolean', '--timeout', str(SERVICE_TIMEOUT_MS),
         '--req', request], capture_output=True, text=True, check=False).stdout


class SnapshotTaker(Node):
    """Watches the mission and takes the requested screenshots."""

    def __init__(self, args):
        super().__init__('gazebo_snapshots',
                         parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.args = args
        self.pending = list(args.at)
        self.drone = None
        self.obstacle = None
        self.started = None
        self.stopped_after_obstacle = None
        self.state = None
        self.due = []  # (moment, wall time to shoot)
        self.create_subscription(Odometry, '/odometry', self._on_odometry, 10)
        self.create_subscription(String, '/mission/events', self._on_mission_event, RELIABLE)
        self.create_subscription(String, '/scenario/events', self._on_scenario_event, RELIABLE)
        self.create_subscription(String, '/mission/state', self._on_state, LATCHED)
        self.create_timer(0.2, self._tick)

    def _on_odometry(self, message):
        position = message.pose.pose.position
        self.drone = (position.x, position.y, position.z)

    def _on_state(self, message):
        self.state = message.data
        if (self.stopped_after_obstacle and message.data == 'following_path'
                and 'replanned' in self.pending):
            self._schedule('replanned', self.args.delay)

    def _on_mission_event(self, message):
        event = json.loads(message.data)
        kind = event['kind']
        if kind == 'mission_started':
            self.started = event['time']
        elif kind == 'waypoint_reached':
            self._schedule(f'waypoint:{event["index"]}', 0.0)
        elif kind == 'replan_triggered' and self.obstacle and not self.stopped_after_obstacle:
            self.stopped_after_obstacle = event['time']
            self._schedule('stop', 0.5)

    def _on_scenario_event(self, message):
        event = json.loads(message.data)
        if event['kind'] == 'obstacle_requested':
            self.obstacle = tuple(event['centre_world'])
            self._schedule('obstacle', 1.0)

    def _schedule(self, moment, delay):
        if moment in self.pending:
            self.pending.remove(moment)
            self.due.append((moment, time.monotonic() + delay))

    def _tick(self):
        if self.started is not None:
            elapsed = self.get_clock().now().nanoseconds * 1e-9 - self.started
            for moment in [m for m in self.pending if m.startswith('time:')]:
                if elapsed >= float(moment.split(':')[1]):
                    self._schedule(moment, 0.0)
        now = time.monotonic()
        for item in [item for item in self.due if item[1] <= now]:
            self.due.remove(item)
            self._shoot(item[0])

    def _shoot(self, moment):
        if self.drone is None:
            return
        target = self.drone
        if self.obstacle is not None:
            target = ((self.drone[0] + self.obstacle[0]) / 2,
                      (self.drone[1] + self.obstacle[1]) / 2, self.drone[2] * 0.6)
        camera = tuple(t + o for t, o in zip(target, self.args.offset))
        qx, qy, qz, qw = look_at(camera, target)
        gz_service('/gui/move_to/pose', 'gz.msgs.GUICamera',
                   f'pose: {{position: {{x: {camera[0]}, y: {camera[1]}, z: {camera[2]}}}, '
                   f'orientation: {{x: {qx}, y: {qy}, z: {qz}, w: {qw}}}}}')
        time.sleep(CAMERA_SETTLE_S)
        before = set(glob.glob(os.path.join(SCREENSHOT_DIRECTORY, '*.png')))
        result = gz_service('/gui/screenshot', 'gz.msgs.StringMsg', 'data: ""')
        saved = None
        for _ in range(50):
            new = set(glob.glob(os.path.join(SCREENSHOT_DIRECTORY, '*.png'))) - before
            if new:
                time.sleep(0.5)  # let the file be written completely
                saved = new.pop()
                break
            time.sleep(0.2)
        if saved is None:
            self.get_logger().error(f'{moment}: no screenshot ({result.strip()})')
            return
        name = f'{self.args.prefix}_gazebo_{moment.replace(":", "")}.png'
        destination = os.path.join(self.args.out, name)
        shutil.move(saved, destination)
        self.get_logger().info(f'{moment}: {destination}')


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--prefix', required=True)
    parser.add_argument('--at', nargs='+', required=True)
    parser.add_argument('--out', default=os.path.join(REPO_ROOT, 'experiments', 'figures'))
    parser.add_argument('--delay', type=float, default=3.0)
    parser.add_argument('--offset', nargs=3, type=float, default=(1.0, 3.0, 3.2),
                        help='camera offset from the looked-at point, world axes, m')
    args = parser.parse_args()
    os.makedirs(args.out, exist_ok=True)
    rclpy.init()
    node = SnapshotTaker(args)
    try:
        while rclpy.ok() and (node.pending or node.due):
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
