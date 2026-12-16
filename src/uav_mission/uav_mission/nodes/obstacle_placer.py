"""obstacle_placer node: creates the obstacles of a test scenario in Gazebo (T3, T4, 8.5).

What and when: section `obstacles` of the scenario (core.scenario_obstacles). Boxes are
created with `gz service /world/<world>/create`, run as a child process so the node keeps
spinning. Nothing is created before TF map -> world exists (SLAM running), so the
footprint of every box on the map is known; that is seconds before arming. The first
transform (drone still on the ground) is kept: map and world do not move against each
other, while Cartographer's estimate of map -> odom jumps by up to ~0.2 m when the drone
accelerates (stage 1, A.3). Every request
and result is published on the scenario event topic; the logger
then watches the obstacle footprint on the SLAM map. Without obstacles the node only waits
for the end of the mission.
"""

import subprocess
from typing import List, Optional, Tuple

from nav_msgs.msg import Odometry
from std_msgs.msg import String

from .node_support import HISTORY_QOS, MissionNode, RELIABLE_QOS, run_node
from ..core.frames import Point2D, Transform2D
from ..core.mission_config import unflatten_parameters
from ..core.mission_messages import Event
from ..core.scenario_obstacles import (
    box_sdf, create_command, creation_succeeded, footprint_in_map, ObstacleSchedule,
    obstacle_settings_from_parameters, placement_warnings, points_as_lists, SpawnOrder)
from ..core.scenario_triggers import CHECKPOINT_DONE_EVENTS, leg_after_checkpoints

SERVICE_TIMEOUT_MS = 5000


class ObstaclePlacerNode(MissionNode):
    """Feeds the schedule with the mission progress and runs the creation commands."""

    def __init__(self) -> None:
        super().__init__('obstacle_placer')
        self.settings = obstacle_settings_from_parameters(
            unflatten_parameters(self.flat_parameters))
        self.schedule = ObstacleSchedule(self.settings)
        self._drone_world: Optional[Point2D] = None
        self._targets_map: List[Point2D] = []
        self._reached = 0
        self._world_to_map: Optional[Transform2D] = None
        self._running: List[Tuple[SpawnOrder, subprocess.Popen]] = []
        self._reported_postponed = set()
        self._event_publisher = self.create_publisher(String, self.topic('scenario_events'),
                                                      HISTORY_QOS)
        self.create_subscription(String, self.topic('mission_events'), self._on_mission_event,
                                 RELIABLE_QOS)
        self.create_subscription(Odometry, self.topic('odometry'), self._on_odometry, 10)
        self.subscribe_mission_state()
        self.create_timer(1.0 / self.config.rates.control, self._tick)
        names = ', '.join(spec.name for spec in self.settings.obstacles) or 'none'
        self.get_logger().info(f'Scenario obstacles: {names}')

    def _on_mission_event(self, message: String) -> None:
        event = Event.from_json(message.data)
        if event.kind == 'mission_started':
            self._targets_map = [tuple(target) for target in event.data['targets']]
        elif event.kind in CHECKPOINT_DONE_EVENTS:
            self._reached = int(event.data['index'])

    def _on_odometry(self, message: Odometry) -> None:
        # /odometry is in the Gazebo world frame (README, "Frames").
        self._drone_world = (message.pose.pose.position.x, message.pose.pose.position.y)

    def _tick(self) -> None:
        now = self.now_seconds()
        if now <= 0.0:
            return
        state = None if self.mission_state is None else self.mission_state.value
        if self._world_to_map is None:
            transform = self.lookup_pose(self.config.frames.map,
                                         self.config.frames.command_reference)
            self._world_to_map = None if transform is None else transform.planar
        if self._world_to_map is not None:
            orders = self.schedule.update(now, state,
                                          leg_after_checkpoints(self._reached, state),
                                          self._drone_world)
            for order in orders:
                self._create(order, now, self._world_to_map)
        for name, clearance in self.schedule.postponed.items():
            if name not in self._reported_postponed and name in self.schedule.pending:
                self._reported_postponed.add(name)
                self._publish('obstacle_postponed', now, name=name,
                              drone_clearance=clearance)
        self._collect_results(now)
        if not self._running:
            self.finish_if_mission_over()

    def _create(self, order: SpawnOrder, now: float, world_to_map: Transform2D) -> None:
        spec = order.spec
        footprint = footprint_in_map(order.centre, (spec.size_x, spec.size_y), world_to_map)
        map_to_world = world_to_map.inverse()
        targets_world = [map_to_world.apply(target) for target in self._targets_map]
        warnings = placement_warnings(order.centre, spec, self._drone_world, targets_world,
                                      self.config.map.planning_inflation,
                                      self.config.map.safety_margin)
        for warning in warnings:
            self.get_logger().warning(f'Obstacle {spec.name}: {warning}')
        sdf = box_sdf(spec.name, order.centre, spec.size_x, spec.size_y, spec.height)
        command = create_command(self.settings.world_name, sdf, SERVICE_TIMEOUT_MS)
        process = subprocess.Popen(command, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                   text=True)
        self._running.append((order, process))
        self._publish('obstacle_requested', now, name=spec.name,
                      centre_world=list(order.centre), size=[spec.size_x, spec.size_y,
                                                             spec.height],
                      trigger=spec.trigger, trigger_leg=spec.trigger_leg,
                      drone_world=(None if self._drone_world is None
                                   else list(self._drone_world)),
                      footprint_map=points_as_lists(footprint),
                      warnings=warnings)
        self.get_logger().info(f'Creating obstacle {spec.name} at {order.centre} (world)')

    def _collect_results(self, now: float) -> None:
        still_running = []
        for order, process in self._running:
            if process.poll() is None:
                still_running.append((order, process))
                continue
            output = process.communicate()[0].strip()
            success = creation_succeeded(process.returncode, output)
            self._publish('obstacle_created', now, name=order.spec.name, success=success,
                          detail=output[-200:])
            log = self.get_logger().info if success else self.get_logger().error
            log(f'Obstacle {order.spec.name}: created={success} {output[-200:]}')
        self._running = still_running

    def _publish(self, kind: str, now: float, **data) -> None:
        self.publish_event(self._event_publisher, Event(kind, now, data))


def main(args=None) -> None:
    """Entry point."""
    run_node(ObstaclePlacerNode, args)
