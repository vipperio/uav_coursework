#!/usr/bin/env python3
"""Check that the route targets are reachable with the safety margin from a start pose.

Rasterises the walls of the Gazebo world (SDF) into a GridMap, inflates them by the
configured safety margin and runs the configured planner over the whole route, using
exactly the core code the mission uses. Prints clearances and per-leg planning results.

Usage:
  python3 scripts/check_start_pose.py [--world PATH] [--start X Y] [--resolution R]
Without --world the maze.sdf installed with ardupilot_gz_gazebo is used.
"""

import argparse
import math
import os
import sys
import xml.etree.ElementTree as ElementTree

import numpy as np
import yaml

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PACKAGE_DIR = os.path.join(REPO_ROOT, 'src', 'uav_mission')
sys.path.insert(0, PACKAGE_DIR)

from uav_mission.core.grid_map import GridMap  # noqa: E402
from uav_mission.core.mission_config import load_mission_config  # noqa: E402
from uav_mission.core.path_geometry import (  # noqa: E402
    cells_to_world, count_move_types, path_length)
from uav_mission.core.path_smoothing import smooth_path  # noqa: E402
from uav_mission.core.planners.planner_factory import create_planner  # noqa: E402
from uav_mission.core.traversability import TraversabilityGrid  # noqa: E402

CONFIG_DIR = os.path.join(PACKAGE_DIR, 'config')
MAP_PADDING_M = 1.0


def find_default_world():
    from ament_index_python.packages import get_package_share_directory
    return os.path.join(get_package_share_directory('ardupilot_gz_gazebo'),
                        'worlds', 'maze.sdf')


def read_pose(element):
    values = [float(v) for v in element.text.split()]
    yaw = math.radians(values[5]) if element.get('degrees') == 'true' else values[5]
    return values[0], values[1], yaw


def wall_rectangles(world_path):
    """Axis-aligned (xmin, xmax, ymin, ymax) of every collision box of the 'maze' model."""
    tree = ElementTree.parse(world_path)
    maze = next(m for m in tree.iter('model') if m.get('name') == 'maze')
    rectangles = []
    for link in maze.findall('link'):
        link_x, link_y, yaw = read_pose(link.find('pose'))
        collision = link.find('collision')
        offset_x, offset_y, _ = read_pose(collision.find('pose'))
        size_x, size_y, _ = (float(v) for v in collision.find('.//size').text.split())
        center_x = link_x + offset_x * math.cos(yaw) - offset_y * math.sin(yaw)
        center_y = link_y + offset_x * math.sin(yaw) + offset_y * math.cos(yaw)
        half_x = abs(size_x / 2 * math.cos(yaw)) + abs(size_y / 2 * math.sin(yaw))
        half_y = abs(size_x / 2 * math.sin(yaw)) + abs(size_y / 2 * math.cos(yaw))
        rectangles.append((link.get('name'), center_x - half_x, center_x + half_x,
                           center_y - half_y, center_y + half_y))
    return rectangles


def rasterise(rectangles, resolution, threshold):
    xmin = min(r[1] for r in rectangles) - MAP_PADDING_M
    ymin = min(r[3] for r in rectangles) - MAP_PADDING_M
    width = int(math.ceil((max(r[2] for r in rectangles) + MAP_PADDING_M - xmin) / resolution))
    height = int(math.ceil((max(r[4] for r in rectangles) + MAP_PADDING_M - ymin) / resolution))
    values = np.zeros((height, width), dtype=np.int16)
    for _, x0, x1, y0, y1 in rectangles:
        # A cell is occupied if its square overlaps the wall.
        c0 = int(math.floor((x0 - xmin) / resolution))
        c1 = int(math.ceil((x1 - xmin) / resolution))
        r0 = int(math.floor((y0 - ymin) / resolution))
        r1 = int(math.ceil((y1 - ymin) / resolution))
        values[r0:r1, c0:c1] = 100
    return GridMap(width, height, resolution, xmin, ymin, values.ravel().tolist(), threshold)


def clearance(point, rectangles):
    """Distance from a point to the nearest wall surface and the wall name."""
    best = (math.inf, '')
    for name, x0, x1, y0, y1 in rectangles:
        dx = max(x0 - point[0], 0.0, point[0] - x1)
        dy = max(y0 - point[1], 0.0, point[1] - y1)
        best = min(best, (math.hypot(dx, dy), name))
    return best


def main():
    with open(os.path.join(CONFIG_DIR, 'simulation.yaml'), encoding='utf-8') as stream:
        simulation = yaml.safe_load(stream)
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--world', default=None)
    parser.add_argument('--start', nargs=2, type=float,
                        default=[simulation['spawn_x'], simulation['spawn_y']])
    parser.add_argument('--resolution', type=float, default=0.05)
    parser.add_argument('--config', default=os.path.join(CONFIG_DIR, 'mission.yaml'))
    args = parser.parse_args()

    config = load_mission_config(args.config)
    rectangles = wall_rectangles(args.world or find_default_world())
    grid_map = rasterise(rectangles, args.resolution, config.map.occupied_threshold)
    grid = TraversabilityGrid.from_map(grid_map, config.map.safety_margin, False,
                                       config.map.unknown_cell_cost_factor)
    planner = create_planner(config.planner)
    start = tuple(args.start)
    targets = config.route.targets_from_start(start)
    margin = config.map.safety_margin

    print(f'Start {start}, safety margin {margin} m, resolution {args.resolution} m')
    all_ok = True
    for label, point in [('start', start)] + [(f'P{i + 1}', t) for i, t in enumerate(targets)]:
        distance, wall = clearance(point, rectangles)
        free = not grid.is_blocked(grid_map.world_to_cell(*point))
        all_ok &= free and distance >= margin
        print(f'  {label:5s} ({point[0]:5.2f}; {point[1]:5.2f})  clearance {distance:4.2f} m '
              f'to {wall:7s}  {"OK" if free and distance >= margin else "VIOLATES MARGIN"}')

    total_length = 0.0
    for index, (a, b) in enumerate(zip([start] + targets, targets)):
        result = planner.plan(grid, grid_map.world_to_cell(*a), grid_map.world_to_cell(*b))
        if not result.success:
            all_ok = False
            print(f'  leg {index + 1}: NO PATH ({result.failure_reason})')
            continue
        smoothed = smooth_path(grid, result.cells, config.smoothing.mode,
                               config.smoothing.max_iterations)
        points = [a] + cells_to_world(grid_map, smoothed)[1:-1] + [b]
        length = path_length(points)
        total_length += length
        straight, diagonal = count_move_types(result.cells)
        print(f'  leg {index + 1}: length {length:5.2f} m, waypoints {len(points)}, '
              f'expanded {result.expanded_cells}, straight/diagonal {straight}/{diagonal}, '
              f'time {result.planning_time_ms:.1f} ms')
    print(f'Total planned length {total_length:.2f} m')
    print('RESULT:', 'all targets reachable with margin' if all_ok else 'PROBLEM')
    return 0 if all_ok else 1


if __name__ == '__main__':
    sys.exit(main())
