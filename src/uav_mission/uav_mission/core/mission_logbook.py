"""Run journal of the mission logger: events, telemetry rows and the table 7 report (FR-13).

The logger node only subscribes and calls these methods; files are written by RunWriter.
Output of one run: <root>/<scenario>/<start time>/{metrics.json, telemetry.csv, events.jsonl,
paths.json, map.pgm, map.yaml}.
"""

import csv
from dataclasses import dataclass
import json
import os
from typing import Any, Dict, List, Mapping, Optional

from .frames import Point2D, Pose3D
from .grid_map import GridMap
from .map_export import map_metadata, map_to_pgm
from .mission_messages import Event, PlanReport
from .mission_metrics import MissionMetricsRecorder
from .mission_state_machine import MissionState, TERMINAL_STATES
from .scenario_obstacles import ObstacleMapTracker, points_as_lists

TELEMETRY_COLUMNS = (
    'time', 'state', 'map_x', 'map_y', 'height', 'map_yaw', 'odom_x', 'odom_y', 'odom_z',
    'cmd_vx', 'cmd_vy', 'cmd_vz', 'cmd_time',
    'scan_min', 'target_x', 'target_y', 'target_distance')
METRICS_FILE = 'metrics.json'
TELEMETRY_FILE = 'telemetry.csv'
EVENTS_FILE = 'events.jsonl'
PATHS_FILE = 'paths.json'
MAP_IMAGE_FILE = 'map.pgm'
MAP_METADATA_FILE = 'map.yaml'


def run_directory(root: str, scenario: str, started: str) -> str:
    """experiments/<scenario>/<start time>."""
    return os.path.join(root, scenario, started)


@dataclass
class TelemetrySample:
    """Latest values the logger has received."""

    pose: Optional[Pose3D] = None
    odometry: Optional[Pose3D] = None
    command: Optional[tuple] = None
    scan_min: Optional[float] = None


class MissionLogbook:
    """Collects everything one run produces and builds the final report."""

    def __init__(self, scenario: str, min_travel_step: float,
                 parameters: Mapping[str, Any]) -> None:
        self.scenario = scenario
        self.parameters = dict(parameters)
        self.recorder = MissionMetricsRecorder(min_travel_step)
        self.journal: List[Dict[str, Any]] = []
        self.telemetry: List[Dict[str, Any]] = []
        self.sample = TelemetrySample()
        self.state: Optional[MissionState] = None
        self.final_reason = ''
        self.ready_for_mission = False
        self.targets: List[Point2D] = []
        self.target_index = 0
        self.in_flight = False
        self.paths: List[Dict[str, Any]] = []
        self.last_map: Optional[GridMap] = None
        self.obstacles = ObstacleMapTracker()

    @property
    def is_finished(self) -> bool:
        """True once the mission reached COMPLETED or FAILED."""
        return self.state in TERMINAL_STATES

    def on_state(self, state_name: str) -> None:
        """Mission state topic."""
        self.state = MissionState(state_name)

    def on_event(self, source: str, event: Event) -> None:
        """Mission, safety and follower events go to the journal; some feed the metrics."""
        self.journal.append({'source': source, 'kind': event.kind, 'time': event.time,
                             **event.data})
        handler = {
            'mission_started': self._on_mission_started,
            'mission_finished': self._on_mission_finished,
            'waypoint_reached': self._on_waypoint_reached,
            'waypoint_skipped': self._on_waypoint_skipped,
            'state_changed': self._on_state_changed,
            'ready_for_mission': self._on_ready,
        }.get(event.kind)
        if handler is not None and source == 'mission':
            handler(event)
        if source == 'scenario' and event.kind == 'obstacle_requested' and (
                event.data.get('footprint_map') is not None):
            corners = event.data['footprint_map']
            self.obstacles.add(str(event.data['name']), event.time,
                               (tuple(corners[0]), tuple(corners[1])))

    def on_path(self, points: List[Point2D], now: float) -> None:
        """A published path (planning frame), kept for the figures of the run."""
        self.paths.append({'time': now, 'points': points_as_lists(points)})

    def on_map(self, grid_map: GridMap, now: float) -> None:
        """SLAM map update: keep the newest, note when created obstacles appear on it."""
        self.last_map = grid_map
        for obstacle in self.obstacles.on_map(grid_map, now):
            self.journal.append({'source': 'logger', 'kind': 'obstacle_on_map', 'time': now,
                                 'name': obstacle.name,
                                 'delay_s': now - obstacle.requested_time})

    def _on_mission_started(self, event: Event) -> None:
        self.in_flight = True
        self.targets = [tuple(target) for target in event.data['targets']]
        self.recorder.mark_mission_start(event.time)

    def _on_mission_finished(self, event: Event) -> None:
        self.in_flight = False
        self.recorder.mark_mission_end(event.time, bool(event.data['success']))

    def _on_waypoint_reached(self, event: Event) -> None:
        self.recorder.record_waypoint(int(event.data['index']), tuple(event.data['target']),
                                      tuple(event.data['actual']))
        self.target_index = int(event.data['index'])

    def _on_waypoint_skipped(self, event: Event) -> None:
        self.recorder.record_skipped_waypoint(int(event.data['index']))
        self.target_index = int(event.data['index'])

    def _on_state_changed(self, event: Event) -> None:
        self.final_reason = str(event.data.get('reason', ''))

    def _on_ready(self, event: Event) -> None:
        self.ready_for_mission = True

    def on_plan_report(self, report: PlanReport, now: float) -> None:
        """Planner reports: metrics and journal."""
        self.recorder.record_plan(report)
        self.journal.append({'source': 'planner', 'kind': report.status,
                             'time': now, 'request_id': report.request_id,
                             'is_replan': report.is_replan,
                             'failure_reason': report.failure_reason,
                             'expanded_cells': report.expanded_cells,
                             'planning_time_ms': report.planning_time_ms,
                             'path_length_m': report.path_length_m})

    def on_pose(self, pose: Pose3D) -> None:
        """Drone pose in the planning frame (TF)."""
        self.sample.pose = pose

    def on_odometry(self, pose: Pose3D) -> None:
        """Odometry: travelled distance is counted during the flight only (table 7)."""
        self.sample.odometry = pose
        if self.in_flight:
            self.recorder.record_position(pose.position)

    def on_scan_min(self, distance: Optional[float]) -> None:
        """Nearest valid LiDAR return; the minimum is taken during the flight only."""
        self.sample.scan_min = distance
        if self.in_flight:
            self.recorder.record_obstacle_distance(distance)

    def on_command(self, vx: float, vy: float, vz: float, now: float) -> None:
        """Velocity command sent to ArduPilot (its time shows when commands stopped)."""
        self.sample.command = (vx, vy, vz, now)

    def add_telemetry_row(self, now: float) -> Dict[str, Any]:
        """Append one CSV row with the latest values."""
        sample = self.sample
        pose = sample.pose
        odometry = sample.odometry
        command = sample.command or (None, None, None, None)
        target = (self.targets[self.target_index]
                  if self.target_index < len(self.targets) else None)
        row = {
            'time': now, 'state': None if self.state is None else self.state.value,
            'map_x': None if pose is None else pose.x,
            'map_y': None if pose is None else pose.y,
            'height': None if pose is None else pose.z,
            'map_yaw': None if pose is None else pose.yaw,
            'odom_x': None if odometry is None else odometry.x,
            'odom_y': None if odometry is None else odometry.y,
            'odom_z': None if odometry is None else odometry.z,
            'cmd_vx': command[0], 'cmd_vy': command[1], 'cmd_vz': command[2],
            'cmd_time': command[3],
            'scan_min': sample.scan_min,
            'target_x': None if target is None else target[0],
            'target_y': None if target is None else target[1],
            'target_distance': (None if target is None or pose is None else
                                ((pose.x - target[0]) ** 2 + (pose.y - target[1]) ** 2) ** 0.5),
        }
        self.telemetry.append(row)
        return row

    def build_report(self) -> Dict[str, Any]:
        """Final report: scenario, outcome, table 7 metrics, the parameters used."""
        metrics = self.recorder.report().to_dict()
        return {
            'scenario': self.scenario,
            'final_state': None if self.state is None else self.state.value,
            'final_reason': self.final_reason,
            'ready_for_mission': self.ready_for_mission,
            'targets': [list(target) for target in self.targets],
            'metrics': metrics,
            'obstacles': [obstacle.to_dict() for obstacle in self.obstacles.obstacles],
            'event_counts': self._event_counts(),
            'parameters': self.parameters,
        }

    def _event_counts(self) -> Dict[str, int]:
        counts: Dict[str, int] = {}
        for entry in self.journal:
            counts[entry['kind']] = counts.get(entry['kind'], 0) + 1
        return counts


class RunWriter:
    """Writes the files of one run into its directory."""

    def __init__(self, directory: str) -> None:
        self.directory = directory

    def write(self, logbook: MissionLogbook) -> Dict[str, str]:
        """Write metrics.json, telemetry.csv and events.jsonl; return their paths."""
        os.makedirs(self.directory, exist_ok=True)
        paths = {name: os.path.join(self.directory, name)
                 for name in (METRICS_FILE, TELEMETRY_FILE, EVENTS_FILE)}
        with open(paths[METRICS_FILE], 'w', encoding='utf-8') as stream:
            json.dump(logbook.build_report(), stream, indent=2)
        with open(paths[TELEMETRY_FILE], 'w', encoding='utf-8', newline='') as stream:
            writer = csv.DictWriter(stream, fieldnames=TELEMETRY_COLUMNS)
            writer.writeheader()
            writer.writerows(logbook.telemetry)
        with open(paths[EVENTS_FILE], 'w', encoding='utf-8') as stream:
            for entry in logbook.journal:
                stream.write(json.dumps(entry) + '\n')
        paths[PATHS_FILE] = os.path.join(self.directory, PATHS_FILE)
        with open(paths[PATHS_FILE], 'w', encoding='utf-8') as stream:
            json.dump(logbook.paths, stream)
        if logbook.last_map is not None:
            for name in (MAP_IMAGE_FILE, MAP_METADATA_FILE):
                paths[name] = os.path.join(self.directory, name)
            with open(paths[MAP_IMAGE_FILE], 'wb') as stream:
                stream.write(map_to_pgm(logbook.last_map))
            with open(paths[MAP_METADATA_FILE], 'w', encoding='utf-8') as stream:
                json.dump(map_metadata(logbook.last_map, MAP_IMAGE_FILE), stream)
        return paths
