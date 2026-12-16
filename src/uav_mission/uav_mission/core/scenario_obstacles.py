"""Obstacles of a test scenario (T3, T4, emergency scenarios): what, where and when.

The scenario file lists the boxes as parallel arrays (ROS 2 parameters have no lists of
dictionaries), see config/scenarios/*.yaml, section `obstacles`. Coordinates are in the
Gazebo world frame, where a person (the examiner) points at the maze; with
`relative_to_drone` they are an offset from the drone position at the trigger moment.

Triggers (core.scenario_triggers): `start` - before takeoff (static obstacle, T3);
`following` - `trigger_delay` s after the drone started following the path of leg
`trigger_leg` (dynamic obstacle, T4); `holding` - after arriving at checkpoint `trigger_leg`.
A box is never created on top of the drone: while the drone centre is closer than
`body_clearance` to the box, the creation waits (the drone keeps flying).
"""

from dataclasses import dataclass
import math
from typing import Any, Dict, Iterable, List, Mapping, Optional, Sequence, Tuple

from .frames import Point2D
from .grid_map import GridMap
from .scenario_triggers import ScenarioTrigger, TRIGGER_START
OBSTACLE_ARRAYS = ('names', 'x', 'y', 'size_x', 'size_y', 'height', 'trigger', 'trigger_leg',
                   'trigger_delay', 'relative_to_drone')


@dataclass(frozen=True)
class ObstacleSpec:
    """One box of the scenario."""

    name: str
    x: float
    y: float
    size_x: float
    size_y: float
    height: float
    trigger: str = TRIGGER_START
    trigger_leg: int = 1
    trigger_delay: float = 0.0
    relative_to_drone: bool = False

    def __post_init__(self) -> None:
        if not self.name:
            raise ValueError('obstacle name must not be empty')
        if min(self.size_x, self.size_y, self.height) <= 0.0:
            raise ValueError(f'obstacle {self.name}: sizes must be positive')
        self.make_trigger()  # validates trigger, leg and delay

    def make_trigger(self) -> ScenarioTrigger:
        """A fresh trigger for this obstacle."""
        return ScenarioTrigger(self.trigger, self.trigger_leg, self.trigger_delay)


@dataclass(frozen=True)
class ObstacleSettings:
    """Section `obstacles` of the scenario."""

    obstacles: Tuple[ObstacleSpec, ...] = ()
    body_clearance: float = 0.3
    world_name: str = 'maze'


def obstacle_settings_from_parameters(parameters: Mapping[str, Any]) -> ObstacleSettings:
    """Read the optional `obstacles` section; no section means no obstacles."""
    section = parameters.get('obstacles')
    if not section:
        return ObstacleSettings()
    names = list(section.get('names', []))
    columns = {key: list(section.get(key, [])) for key in OBSTACLE_ARRAYS}
    for key, values in columns.items():
        if len(values) != len(names):
            raise ValueError(f'obstacles.{key} must have {len(names)} values, '
                             f'got {len(values)}')
    obstacles = tuple(
        ObstacleSpec(str(names[i]), float(columns['x'][i]), float(columns['y'][i]),
                     float(columns['size_x'][i]), float(columns['size_y'][i]),
                     float(columns['height'][i]), str(columns['trigger'][i]),
                     int(columns['trigger_leg'][i]), float(columns['trigger_delay'][i]),
                     bool(columns['relative_to_drone'][i]))
        for i in range(len(names)))
    if len({spec.name for spec in obstacles}) != len(obstacles):
        raise ValueError('obstacle names must be unique')
    body_clearance = float(section.get('body_clearance', ObstacleSettings.body_clearance))
    if body_clearance < 0.0:
        raise ValueError('obstacles.body_clearance must be >= 0')
    return ObstacleSettings(obstacles, body_clearance,
                            str(section.get('world_name', ObstacleSettings.world_name)))


def distance_to_box(point: Point2D, centre: Point2D, size_x: float, size_y: float) -> float:
    """Distance from a point to an axis-aligned box footprint (0 inside)."""
    dx = max(abs(point[0] - centre[0]) - size_x / 2.0, 0.0)
    dy = max(abs(point[1] - centre[1]) - size_y / 2.0, 0.0)
    return math.hypot(dx, dy)


@dataclass(frozen=True)
class SpawnOrder:
    """A box to create now, at `centre` (world frame)."""

    spec: ObstacleSpec
    centre: Point2D
    trigger_time: float


class ObstacleSchedule:
    """Decides when each scenario obstacle is created."""

    def __init__(self, settings: ObstacleSettings) -> None:
        self.settings = settings
        self._triggers = {spec.name: spec.make_trigger() for spec in settings.obstacles}
        self._ordered: set = set()
        self.postponed: Dict[str, float] = {}  # name -> drone clearance while waiting

    @property
    def pending(self) -> List[str]:
        """Names of the obstacles not created yet."""
        return [spec.name for spec in self.settings.obstacles if spec.name not in self._ordered]

    def update(self, now: float, state: Optional[str], leg: int,
               drone: Optional[Point2D]) -> List[SpawnOrder]:
        """Obstacles whose trigger has fired and that can be created now.

        state: mission state name; leg: number of the current leg (1 = to checkpoint 1);
        drone: drone position in the world frame, None if unknown.
        """
        orders = []
        for spec in self.settings.obstacles:
            if spec.name in self._ordered or not self._triggers[spec.name].update(
                    now, state, leg):
                continue
            if spec.relative_to_drone and drone is None:
                continue
            centre = ((drone[0] + spec.x, drone[1] + spec.y) if spec.relative_to_drone
                      else (spec.x, spec.y))
            if drone is not None:
                clearance = distance_to_box(drone, centre, spec.size_x, spec.size_y)
                if clearance < self.settings.body_clearance:
                    self.postponed[spec.name] = clearance
                    continue
            self._ordered.add(spec.name)
            orders.append(SpawnOrder(spec, centre, now))
        return orders


def placement_warnings(centre: Point2D, spec: ObstacleSpec, drone: Optional[Point2D],
                       targets: Sequence[Point2D], margin: float,
                       safety_margin: Optional[float] = None) -> List[str]:
    """Why the placement may be unfair or dangerous (all in one frame).

    margin: the planning inflation (safety margin + tracking allowance), the distance that
    makes a cell unusable for the planner. Placing a box that close to the drone is allowed
    (the examiner may do it; the mission must back off or stop), but it is reported, like a
    box next to a checkpoint: inside safety_margin the checkpoint will be skipped, between
    safety_margin and margin it is approached from the nearest free cell.
    """
    safety_margin = margin if safety_margin is None else safety_margin
    warnings = []
    if drone is not None:
        clearance = distance_to_box(drone, centre, spec.size_x, spec.size_y)
        if clearance < margin:
            warnings.append(f'{clearance:.2f} m from the drone, inside the margin zone '
                            f'({margin:.2f} m)')
    for index, target in enumerate(targets):
        clearance = distance_to_box(target, centre, spec.size_x, spec.size_y)
        if clearance < safety_margin:
            warnings.append(f'checkpoint {index + 1} is {clearance:.2f} m from the box, '
                            f'inside the safety margin ({safety_margin:.2f} m): it will be '
                            f'skipped')
        elif clearance < margin:
            warnings.append(f'checkpoint {index + 1} is {clearance:.2f} m from the box, '
                            f'inside the planning zone ({margin:.2f} m): it is approached '
                            f'from the nearest free cell')
    return warnings


def box_sdf(name: str, centre: Point2D, size_x: float, size_y: float, height: float) -> str:
    """SDF of a static red box standing on the ground."""
    geometry = f'<geometry><box><size>{size_x} {size_y} {height}</size></box></geometry>'
    material = ('<material><ambient>0.8 0.1 0.1 1</ambient>'
                '<diffuse>0.8 0.1 0.1 1</diffuse></material>')
    return (f"<sdf version='1.9'><model name='{name}'><static>true</static>"
            f'<pose>{centre[0]} {centre[1]} {height / 2.0} 0 0 0</pose>'
            f"<link name='link'><collision name='collision'>{geometry}</collision>"
            f"<visual name='visual'>{geometry}{material}</visual></link></model></sdf>")


def create_command(world_name: str, sdf: str, timeout_ms: int) -> List[str]:
    """`gz service` command line that creates the model in the running world."""
    return ['gz', 'service', '-s', f'/world/{world_name}/create',
            '--reqtype', 'gz.msgs.EntityFactory', '--reptype', 'gz.msgs.Boolean',
            '--timeout', str(timeout_ms), '--req', f'sdf: "{sdf}"']


def creation_succeeded(return_code: int, output: str) -> bool:
    """`gz service` prints `data: true` when the world accepted the model."""
    return return_code == 0 and 'data: true' in output


def box_corners(centre: Point2D, size_x: float, size_y: float) -> Tuple[Point2D, Point2D]:
    """(min corner, max corner) of the footprint."""
    return ((centre[0] - size_x / 2.0, centre[1] - size_y / 2.0),
            (centre[0] + size_x / 2.0, centre[1] + size_y / 2.0))


def occupied_fraction(grid_map: GridMap, corners: Tuple[Point2D, Point2D]) -> float:
    """Share of the map cells whose centre lies in the footprint that are occupied.

    The footprint is given in the map frame; 0.0 if no cell centre falls inside it.
    """
    (x0, y0), (x1, y1) = corners
    first = grid_map.world_to_cell(x0, y0)
    last = grid_map.world_to_cell(x1, y1)
    cells = 0
    occupied = 0
    for row in range(first[0], last[0] + 1):
        for column in range(first[1], last[1] + 1):
            cell = (row, column)
            if not grid_map.contains(cell):
                continue
            x, y = grid_map.cell_to_world(cell)
            if not (x0 <= x <= x1 and y0 <= y <= y1):
                continue
            cells += 1
            occupied += grid_map.is_occupied(cell)
    return occupied / cells if cells else 0.0


def footprint_in_map(centre_world: Point2D, spec_size: Tuple[float, float],
                     world_to_map) -> Tuple[Point2D, Point2D]:
    """Footprint corners in the map frame (world_to_map: Transform2D; the map and world
    axes are parallel here, a small rotation only widens the box slightly)."""
    corners = box_corners(centre_world, *spec_size)
    points = [world_to_map.apply((x, y)) for x in (corners[0][0], corners[1][0])
              for y in (corners[0][1], corners[1][1])]
    return ((min(p[0] for p in points), min(p[1] for p in points)),
            (max(p[0] for p in points), max(p[1] for p in points)))


def points_as_lists(points: Iterable[Point2D]) -> List[List[float]]:
    """For JSON."""
    return [[float(p[0]), float(p[1])] for p in points]


@dataclass
class TrackedObstacle:
    """A created obstacle and how the SLAM map shows it."""

    name: str
    requested_time: float
    footprint_map: Tuple[Point2D, Point2D]
    first_on_map_time: Optional[float] = None
    max_occupied_fraction: float = 0.0

    def to_dict(self) -> Dict[str, Any]:
        """For the run report."""
        return {'name': self.name, 'requested_time': self.requested_time,
                'footprint_map': points_as_lists(self.footprint_map),
                'first_on_map_time': self.first_on_map_time,
                'map_delay_s': (None if self.first_on_map_time is None
                                else self.first_on_map_time - self.requested_time),
                'max_occupied_fraction': self.max_occupied_fraction}


class ObstacleMapTracker:
    """Checks on every map update whether the created obstacles appear on the SLAM map
    (method 8.4 step 'the map is updated')."""

    def __init__(self) -> None:
        self.obstacles: List[TrackedObstacle] = []

    def add(self, name: str, requested_time: float,
            footprint_map: Tuple[Point2D, Point2D]) -> None:
        """Start watching an obstacle footprint (map frame)."""
        self.obstacles.append(TrackedObstacle(name, requested_time, footprint_map))

    def on_map(self, grid_map: GridMap, now: float) -> List[TrackedObstacle]:
        """Update the occupancy of every footprint; return the ones seen for the first time."""
        first_seen = []
        for obstacle in self.obstacles:
            fraction = occupied_fraction(grid_map, obstacle.footprint_map)
            obstacle.max_occupied_fraction = max(obstacle.max_occupied_fraction, fraction)
            if fraction > 0.0 and obstacle.first_on_map_time is None:
                obstacle.first_on_map_time = now
                first_seen.append(obstacle)
        return first_seen
