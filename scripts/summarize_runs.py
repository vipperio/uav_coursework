#!/usr/bin/env python3
"""Table of the runs of a scenario from their journals (experiments/<scenario>/<time>/).

For every run: result, checkpoint errors (formula (8)), planned length, travelled distance,
expanded cells, planning time, mission duration, minimum LiDAR distance, and the minimum
distance from the drone centre to the walls of the Gazebo world along the flown track
(odometry is in the world frame), which shows whether the safety margin held in flight.

Usage:
  python3 scripts/summarize_runs.py t2_route [--runs DIR ...] [--world PATH] [--markdown]
"""

import argparse
import csv
import glob
import json
import math
import os
import sys

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(REPO_ROOT, 'scripts'))

from check_start_pose import find_default_world, wall_rectangles  # noqa: E402

FLIGHT_STATES = {'planning', 'following_path', 'holding_at_waypoint', 'waiting_for_replan'}


def distance_to_walls(x, y, walls):
    """Distance from a point to the nearest wall rectangle."""
    best = math.inf
    for _, x0, x1, y0, y1 in walls:
        dx = max(x0 - x, 0.0, x - x1)
        dy = max(y0 - y, 0.0, y - y1)
        best = min(best, math.hypot(dx, dy))
    return best


def track_clearance(run_dir, walls):
    """Minimum distance to the walls over telemetry rows recorded between takeoff and
    landing, or None without telemetry."""
    path = os.path.join(run_dir, 'telemetry.csv')
    if not os.path.exists(path):
        return None
    best = None
    with open(path, encoding='utf-8') as stream:
        for row in csv.DictReader(stream):
            if row['state'] not in FLIGHT_STATES or not row['odom_x']:
                continue
            value = distance_to_walls(float(row['odom_x']), float(row['odom_y']), walls)
            best = value if best is None else min(best, value)
    return best


def summarize(run_dir, walls):
    with open(os.path.join(run_dir, 'metrics.json'), encoding='utf-8') as stream:
        report = json.load(stream)
    metrics = report['metrics']
    initial_plans = [plan for plan in metrics['plans'] if plan['success']
                     and not plan['is_replan']]
    return {
        'run': os.path.basename(os.path.normpath(run_dir)),
        'state': report['final_state'],
        'success': metrics['success'],
        'errors': [record['error'] for record in metrics['waypoint_errors']],
        'planned': metrics['planned_path_length_m'],
        'travelled': metrics['travelled_distance_m'],
        'expanded': metrics['expanded_cells_total'],
        'expanded_per_leg': [plan['expanded_cells'] for plan in initial_plans],
        'planning_ms': metrics['planning_time_total_ms'],
        'planning_ms_per_leg': [plan['planning_time_ms'] for plan in initial_plans],
        'replans': metrics['replan_count'],
        'turns': metrics['turn_count'],
        'moves': (metrics['straight_moves'], metrics['diagonal_moves']),
        'duration': metrics['mission_duration_s'],
        'lidar_min': metrics['min_obstacle_distance_m'],
        'wall_min': track_clearance(run_dir, walls),
    }


def fmt(value, digits=2):
    if value is None:
        return '-'
    if isinstance(value, (list, tuple)):
        return '; '.join(fmt(item, digits) for item in value)
    if isinstance(value, float):
        return f'{value:.{digits}f}'
    return str(value)


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('scenario')
    parser.add_argument('--runs', nargs='*', help='run directories (default: all)')
    parser.add_argument('--root', default=os.path.join(REPO_ROOT, 'experiments'))
    parser.add_argument('--world', help='Gazebo world SDF (default: installed maze.sdf)')
    args = parser.parse_args()
    walls = wall_rectangles(args.world or find_default_world())
    runs = args.runs or sorted(glob.glob(os.path.join(args.root, args.scenario, '*', '')))
    rows = [summarize(run, walls) for run in runs
            if os.path.exists(os.path.join(run, 'metrics.json'))]
    columns = [
        ('Run', 'run', None), ('State', 'state', None), ('Errors P1..P5, m', 'errors', 3),
        ('Planned, m', 'planned', 2), ('Travelled, m', 'travelled', 2),
        ('Expanded', 'expanded', None), ('Expanded per leg', 'expanded_per_leg', None),
        ('Planning, ms', 'planning_ms', 1), ('Planning per leg, ms', 'planning_ms_per_leg', 1),
        ('Replans', 'replans', None), ('Turns', 'turns', None),
        ('Straight/diagonal', 'moves', None), ('Duration, s', 'duration', 1),
        ('LiDAR min, m', 'lidar_min', 2), ('Track to walls min, m', 'wall_min', 2)]
    print('| ' + ' | '.join(title for title, _, _ in columns) + ' |')
    print('|' + '---|' * len(columns))
    for row in rows:
        print('| ' + ' | '.join(fmt(row[key], digits) if digits is not None else fmt(row[key])
                                for _, key, digits in columns) + ' |')


if __name__ == '__main__':
    main()
