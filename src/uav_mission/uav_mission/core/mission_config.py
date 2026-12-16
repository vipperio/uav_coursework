"""Typed, validated mission configuration read from the ROS 2 parameter YAML (NFR-2)."""

from dataclasses import dataclass, field
import math
from typing import Any, Dict, List, Mapping, Optional, Tuple

import yaml

from .mission_route import MissionRoute
from .path_following import FollowerSettings
from .path_smoothing import SmoothingMode
from .planners.planner_factory import PlannerSettings
from .service_retry import RetrySettings

# Limits from the methodology (section 9), not variant values.
MIN_SAFETY_MARGIN_M = 0.3
SPEED_LIMIT_RANGE_MPS = (0.3, 1.0)
MIN_EXPERIMENT_VALUES = 3
ROS_PARAMETERS_KEY = 'ros__parameters'


@dataclass(frozen=True)
class ScenarioSettings:
    """Which test scenario runs (T1 readiness only, T2.. full flight)."""

    name: str
    fly_mission: bool


@dataclass(frozen=True)
class MapSettings:
    """How the occupancy grid is turned into a planning grid."""

    occupied_threshold: int
    allow_unknown_cells: bool
    unknown_cell_cost_factor: float
    safety_margin: float
    tracking_error_allowance: float = 0.0
    scan_overlay_enabled: bool = False
    scan_overlay_max_range: float = 0.0

    @property
    def planning_inflation(self) -> float:
        """Inflation radius used for planning: safety margin plus tracking allowance."""
        return self.safety_margin + self.tracking_error_allowance


@dataclass(frozen=True)
class SmoothingSettings:
    """Path shortening mode."""

    mode: SmoothingMode
    max_iterations: int


@dataclass(frozen=True)
class WaypointSettings:
    """Arrival check for checkpoints and the hover after arrival."""

    acceptance_tolerance: float
    settle_time: float
    hold_time: float = 0.0


@dataclass(frozen=True)
class ObstacleDetectionSettings:
    """LiDAR-based stop criteria."""

    critical_distance: float
    stop_distance_ahead: float
    heading_sector_half_angle: float
    goal_clearance: float = 0.0
    # Any return closer than this in the wide sector around the direction of motion stops
    # the drone too (an obstacle beside the path, inside the safety margin); 0 disables.
    near_stop_distance: float = 0.0
    near_sector_half_angle: float = 0.0
    # Returns in the heading sector stop the drone only if they lie closer than this to the
    # next stop_distance_ahead metres of the path (an obstacle the path already goes around
    # does not); 0: every return in the sector counts.
    path_corridor_half_width: float = 0.0


@dataclass(frozen=True)
class FlightSettings:
    """Takeoff, altitude hold and the ArduCopter mode numbers."""

    takeoff_altitude: float
    takeoff_reached_ratio: float
    altitude_hold_gain: float
    max_vertical_speed: float
    guided_mode: int
    land_mode: int
    # Below this height above the ground (after takeoff) the drone has fallen or crashed:
    # failsafe. 0 disables the check.
    min_flight_height: float = 0.0


@dataclass(frozen=True)
class ServiceCallSettings:
    """Retry policy of the ArduPilot service calls."""

    default: RetrySettings
    prearm: RetrySettings


@dataclass(frozen=True)
class ReplanningSettings:
    """Pause between failed planning attempts and how often the path is re-validated."""

    retry_delay: float
    path_check_period: float
    skip_blocked_waypoint_after: float = 0.0


@dataclass(frozen=True)
class RateSettings:
    """Loop rates, Hz of simulation time."""

    control: float
    safety: float
    telemetry: float


@dataclass(frozen=True)
class MetricsSettings:
    """Thresholds of the table 7 metrics."""

    min_turn_angle: float
    min_travel_step: float


@dataclass(frozen=True)
class LoggingSettings:
    """Where the run journal goes and how long nodes linger after the end."""

    output_root: str
    finish_delay: float


@dataclass(frozen=True)
class FrameSettings:
    """Frame names: planning frame, body, and the frame ArduPilot velocity commands use."""

    map: str
    base_link: str
    command_reference: str
    command_frame_id: str
    height_reference: str


REQUIRED_TIMEOUTS = ('system_ready', 'takeoff', 'leg', 'mission', 'replan', 'landing')
REQUIRED_FRESHNESS = ('odometry', 'scan', 'map', 'tf', 'vehicle_status')
REQUIRED_TOPICS = ('vehicle_status', 'velocity_command', 'odometry', 'scan', 'map',
                   'mission_state', 'mission_goal', 'mission_events', 'planned_path',
                   'plan_reports', 'safety_events', 'safety_status', 'follower_events')
REQUIRED_SERVICES = ('prearm_check', 'mode_switch', 'arm_motors', 'takeoff')


@dataclass(frozen=True)
class MissionConfig:
    """Everything the mission needs, validated."""

    route: MissionRoute
    planner: PlannerSettings
    map: MapSettings
    smoothing: SmoothingSettings
    following: FollowerSettings
    waypoint: WaypointSettings
    obstacle_detection: ObstacleDetectionSettings
    takeoff_altitude: float
    timeouts: Dict[str, float]
    data_freshness: Dict[str, float]
    scenario: Optional[ScenarioSettings] = None
    start_search_radius: float = 0.0
    goal_search_radius: float = 0.0
    flight: Optional[FlightSettings] = None
    service_calls: Optional[ServiceCallSettings] = None
    replanning: Optional[ReplanningSettings] = None
    rates: Optional[RateSettings] = None
    metrics: Optional[MetricsSettings] = None
    logging: Optional[LoggingSettings] = None
    frames: Optional[FrameSettings] = None
    topics: Dict[str, str] = field(default_factory=dict)
    services: Dict[str, str] = field(default_factory=dict)
    required_nodes: Tuple[str, ...] = ()
    node_output_topics: Dict[str, str] = field(default_factory=dict)


def _section(parameters: Mapping[str, Any], name: str) -> Mapping[str, Any]:
    try:
        return parameters[name]
    except KeyError:
        raise ValueError(f'Missing configuration section: {name}') from None


def _require_positive(name: str, value: float) -> float:
    if not value > 0.0:
        raise ValueError(f'{name} must be positive, got {value}')
    return float(value)


def _require_non_negative(name: str, value: float) -> float:
    if value < 0.0:
        raise ValueError(f'{name} must not be negative, got {value}')
    return float(value)


def _positive_table(section: Mapping[str, Any], required: Tuple[str, ...],
                    title: str) -> Dict[str, float]:
    missing = [name for name in required if name not in section]
    if missing:
        raise ValueError(f'Missing {title}: {", ".join(missing)}')
    return {name: _require_positive(name, value) for name, value in section.items()}


def _name_table(section: Mapping[str, Any], required: Tuple[str, ...],
                title: str) -> Dict[str, str]:
    missing = [name for name in required if not section.get(name)]
    if missing:
        raise ValueError(f'Missing {title}: {", ".join(missing)}')
    return {name: str(value) for name, value in section.items()}


def mission_config_from_parameters(parameters: Mapping[str, Any]) -> MissionConfig:
    """Build and validate a MissionConfig from the nested parameter dictionary."""
    route = _section(parameters, 'route')
    planner = _section(parameters, 'planner')
    map_section = _section(parameters, 'map')
    smoothing = _section(parameters, 'smoothing')
    following = _section(parameters, 'path_following')
    waypoint = _section(parameters, 'waypoint')
    detection = _section(parameters, 'obstacle_detection')
    flight = _section(parameters, 'flight')

    safety_margin = float(map_section['safety_margin'])
    if safety_margin < MIN_SAFETY_MARGIN_M:
        raise ValueError(f'safety_margin must be >= {MIN_SAFETY_MARGIN_M} m')
    max_speed = float(following['max_speed'])
    if not SPEED_LIMIT_RANGE_MPS[0] <= max_speed <= SPEED_LIMIT_RANGE_MPS[1]:
        raise ValueError(f'max_speed must be within {SPEED_LIMIT_RANGE_MPS} m/s')
    takeoff_altitude = _require_positive('takeoff_altitude', flight['takeoff_altitude'])

    return MissionConfig(
        route=MissionRoute.from_offset_lists(route['offsets_x'], route['offsets_y']),
        planner=PlannerSettings(str(planner['algorithm']), int(planner['neighborhood']),
                                str(planner['heuristic']), float(planner['heuristic_weight'])),
        map=MapSettings(
            int(map_section['occupied_threshold']), bool(map_section['allow_unknown_cells']),
            float(map_section['unknown_cell_cost_factor']), safety_margin,
            _require_non_negative('tracking_error_allowance',
                                  map_section.get('tracking_error_allowance', 0.0)),
            bool(map_section.get('scan_overlay_enabled', False)),
            _require_non_negative('scan_overlay_max_range',
                                  map_section.get('scan_overlay_max_range', 0.0))),
        smoothing=SmoothingSettings(SmoothingMode(smoothing['mode']),
                                    int(smoothing['max_iterations'])),
        following=FollowerSettings(
            max_speed, float(following['min_speed']), float(following['approach_gain']),
            float(following['lookahead_distance']),
            float(following.get('corner_angle_threshold', math.pi)),
            float(following.get('corner_switch_distance', 0.0))),
        waypoint=WaypointSettings(
            _require_positive('acceptance_tolerance', waypoint['acceptance_tolerance']),
            float(waypoint['settle_time']),
            _require_non_negative('hold_time', waypoint.get('hold_time', 0.0))),
        obstacle_detection=ObstacleDetectionSettings(
            _require_positive('critical_distance', detection['critical_distance']),
            _require_positive('stop_distance_ahead', detection['stop_distance_ahead']),
            _require_positive('heading_sector_half_angle',
                              detection['heading_sector_half_angle']),
            _require_non_negative('goal_clearance', detection.get('goal_clearance', 0.0)),
            _require_non_negative('near_stop_distance',
                                  detection.get('near_stop_distance', 0.0)),
            _require_non_negative('near_sector_half_angle',
                                  detection.get('near_sector_half_angle', 0.0)),
            _require_non_negative('path_corridor_half_width',
                                  detection.get('path_corridor_half_width', 0.0))),
        takeoff_altitude=takeoff_altitude,
        timeouts=_positive_table(_section(parameters, 'timeouts'), REQUIRED_TIMEOUTS,
                                 'timeouts'),
        data_freshness=_positive_table(_section(parameters, 'data_freshness'),
                                       REQUIRED_FRESHNESS, 'data freshness limits'),
        **_node_sections(parameters, planner, flight, takeoff_altitude),
    )


def _goal_search_radius(parameters: Mapping[str, Any], planner: Mapping[str, Any]) -> float:
    """Goal search radius, at most the tracking allowance (the checkpoint keeps the margin)."""
    radius = _require_non_negative('goal_search_radius', planner.get('goal_search_radius', 0.0))
    allowance = float(_section(parameters, 'map').get('tracking_error_allowance', 0.0))
    if radius > allowance:
        raise ValueError('goal_search_radius must not exceed tracking_error_allowance')
    return radius


def _skip_blocked_waypoint_after(parameters: Mapping[str, Any],
                                 replanning: Mapping[str, Any]) -> float:
    """Delay before a blocked checkpoint is skipped; shorter than the replanning timeout."""
    delay = _require_non_negative('skip_blocked_waypoint_after',
                                  replanning.get('skip_blocked_waypoint_after', 0.0))
    if delay > 0.0 and delay >= float(_section(parameters, 'timeouts')['replan']):
        raise ValueError('skip_blocked_waypoint_after must be shorter than timeouts.replan')
    return delay


def _node_sections(parameters: Mapping[str, Any], planner: Mapping[str, Any],
                   flight: Mapping[str, Any], takeoff_altitude: float) -> Dict[str, Any]:
    """Sections only the ROS nodes need; absent in minimal configurations (offline tools)."""
    if 'topics' not in parameters:
        return {}
    scenario = _section(parameters, 'scenario')
    calls = _section(parameters, 'service_calls')
    replanning = _section(parameters, 'replanning')
    rates = _section(parameters, 'rates')
    metrics = _section(parameters, 'metrics')
    logging = _section(parameters, 'logging')
    frames = _section(parameters, 'frames')
    ratio = float(flight['takeoff_reached_ratio'])
    if not 0.0 < ratio <= 1.0:
        raise ValueError('takeoff_reached_ratio must be in (0, 1]')
    call_timeout = float(calls['call_timeout'])
    retry_delay = float(calls['retry_delay'])
    return dict(
        scenario=ScenarioSettings(str(scenario['name']), bool(scenario['fly_mission'])),
        start_search_radius=_require_non_negative('start_search_radius',
                                                  planner['start_search_radius']),
        goal_search_radius=_goal_search_radius(parameters, planner),
        flight=FlightSettings(
            takeoff_altitude, ratio,
            _require_positive('altitude_hold_gain', flight['altitude_hold_gain']),
            _require_positive('max_vertical_speed', flight['max_vertical_speed']),
            int(flight['guided_mode']), int(flight['land_mode']),
            _min_flight_height(flight, takeoff_altitude)),
        service_calls=ServiceCallSettings(
            RetrySettings(int(calls['max_attempts']), call_timeout, retry_delay),
            RetrySettings(int(calls['prearm_max_attempts']), call_timeout, retry_delay)),
        replanning=ReplanningSettings(
            _require_non_negative('retry_delay', replanning['retry_delay']),
            _require_positive('path_check_period', replanning['path_check_period']),
            _skip_blocked_waypoint_after(parameters, replanning)),
        rates=RateSettings(_require_positive('control', rates['control']),
                           _require_positive('safety', rates['safety']),
                           _require_positive('telemetry', rates['telemetry'])),
        metrics=MetricsSettings(
            _require_non_negative('min_turn_angle', metrics['min_turn_angle']),
            _require_non_negative('min_travel_step', metrics['min_travel_step'])),
        logging=LoggingSettings(str(logging['output_root']),
                                _require_non_negative('finish_delay', logging['finish_delay'])),
        frames=FrameSettings(str(frames['map']), str(frames['base_link']),
                             str(frames['command_reference']), str(frames['command_frame_id']),
                             str(frames['height_reference'])),
        topics=_name_table(_section(parameters, 'topics'), REQUIRED_TOPICS, 'topics'),
        services=_name_table(_section(parameters, 'services'), REQUIRED_SERVICES, 'services'),
        required_nodes=tuple(str(name) for name in
                             _section(parameters, 'readiness')['required_nodes']),
        node_output_topics=parse_node_topics(
            _section(parameters, 'readiness').get('node_output_topics', [])),
    )


def _min_flight_height(flight: Mapping[str, Any], takeoff_altitude: float) -> float:
    value = _require_non_negative('min_flight_height', flight.get('min_flight_height', 0.0))
    if value >= takeoff_altitude:
        raise ValueError('min_flight_height must be below the takeoff altitude')
    return value


def parse_node_topics(entries) -> Dict[str, str]:
    """["node=/topic", ...] -> {node: topic} (ROS 2 parameters have no dictionaries)."""
    result = {}
    for entry in entries:
        node, separator, topic = str(entry).partition('=')
        if not separator or not node or not topic:
            raise ValueError(f'Expected "node=/topic", got {entry!r}')
        result[node.strip()] = topic.strip()
    return result


def missing_nodes(required, running, topic_has_publisher, node_topics) -> List[str]:
    """Required nodes neither in the graph list nor publishing on their output topic."""
    return [name for name in required if name not in running and not (
        name in node_topics and topic_has_publisher(node_topics[name]))]


def extract_ros_parameters(document: Mapping[str, Any]) -> Mapping[str, Any]:
    """Return the ros__parameters block of the first node entry in a ROS 2 params file."""
    for node_entry in document.values():
        if isinstance(node_entry, Mapping) and ROS_PARAMETERS_KEY in node_entry:
            return node_entry[ROS_PARAMETERS_KEY]
    raise ValueError('No ros__parameters section found')


def load_mission_config(path: str) -> MissionConfig:
    """Read a ROS 2 parameter YAML file and build the MissionConfig."""
    with open(path, encoding='utf-8') as stream:
        document = yaml.safe_load(stream)
    return mission_config_from_parameters(extract_ros_parameters(document))


def flatten_parameters(parameters: Mapping[str, Any], prefix: str = '') -> Dict[str, Any]:
    """Nested dict -> {'section.key': value}, the naming ROS 2 uses for nested params."""
    flat: Dict[str, Any] = {}
    for key, value in parameters.items():
        name = f'{prefix}{key}'
        if isinstance(value, Mapping):
            flat.update(flatten_parameters(value, f'{name}.'))
        else:
            flat[name] = value
    return flat


def unflatten_parameters(flat: Mapping[str, Any]) -> Dict[str, Any]:
    """{'section.key': value} -> nested dict (inverse of flatten_parameters)."""
    nested: Dict[str, Any] = {}
    for name, value in flat.items():
        node = nested
        *parents, leaf = name.split('.')
        for parent in parents:
            node = node.setdefault(parent, {})
        node[leaf] = value
    return nested


@dataclass(frozen=True)
class ExperimentPlan:
    """Series T5: one studied parameter, its values, the base value (section 9)."""

    studied_parameter: str
    base_value: float
    values: Tuple[float, ...]
    repetitions: int

    @classmethod
    def from_dict(cls, document: Mapping[str, Any]) -> 'ExperimentPlan':
        """Validate the experiment description."""
        values = tuple(float(value) for value in document['values'])
        base = float(document['base_value'])
        repetitions = int(document['repetitions'])
        if len(values) < MIN_EXPERIMENT_VALUES:
            raise ValueError(f'At least {MIN_EXPERIMENT_VALUES} values are required')
        if not any(math.isclose(base, value) for value in values):
            raise ValueError('The base value must be one of the experiment values')
        if repetitions < 1:
            raise ValueError('repetitions must be at least 1')
        return cls(str(document['studied_parameter']), base, values, repetitions)

    def parameter_overrides(self) -> List[Dict[str, float]]:
        """One {flattened_name: value} override per run, repetitions included."""
        return [{self.studied_parameter: value}
                for value in self.values for _ in range(self.repetitions)]


def apply_overrides(parameters: Mapping[str, Any],
                    overrides: Mapping[str, Any]) -> Dict[str, Any]:
    """Copy of the nested parameters with dotted-name overrides applied."""
    flat = flatten_parameters(parameters)
    for name in overrides:
        if name not in flat:
            raise KeyError(f'Unknown parameter: {name}')
    flat.update(overrides)
    return unflatten_parameters(flat)
