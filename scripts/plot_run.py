#!/usr/bin/env python3
"""Picture of one run from its journal: what RViz would show, drawn from the saved data.

Layers (planning frame `map`): the final SLAM map (occupied / free / unknown), the zone
closer than the safety margin to an obstacle (where the plan must not go), the planned
paths (the first one solid, replacements dashed), the flown track from the telemetry, the
route checkpoints with the acceptance tolerance, the scenario obstacles and the places
where the drone stopped to replan.

Usage: python3 scripts/plot_run.py RUN_DIR [--out PNG] [--title TEXT] [--zoom X0 X1 Y0 Y1]
Default output: experiments/figures/<scenario>_<run>_map.png
"""

import argparse
import csv
import json
import os
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import Circle, Patch, Rectangle  # noqa: E402
import numpy as np  # noqa: E402

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(REPO_ROOT, 'src', 'uav_mission'))

from uav_mission.core.map_export import map_from_pgm  # noqa: E402
from uav_mission.core.traversability import TraversabilityGrid  # noqa: E402

FLIGHT_STATES = ('planning', 'following_path', 'holding_at_waypoint', 'waiting_for_replan')
MARGIN_FALLBACK_M = 0.7


def load_run(run_dir):
    with open(os.path.join(run_dir, 'metrics.json'), encoding='utf-8') as stream:
        report = json.load(stream)
    with open(os.path.join(run_dir, 'map.yaml'), encoding='utf-8') as stream:
        metadata = json.load(stream)
    with open(os.path.join(run_dir, metadata['image']), 'rb') as stream:
        grid_map = map_from_pgm(stream.read(), metadata)
    paths = []
    if os.path.exists(os.path.join(run_dir, 'paths.json')):
        with open(os.path.join(run_dir, 'paths.json'), encoding='utf-8') as stream:
            paths = json.load(stream)
    with open(os.path.join(run_dir, 'telemetry.csv'), encoding='utf-8') as stream:
        telemetry = list(csv.DictReader(stream))
    events = []
    with open(os.path.join(run_dir, 'events.jsonl'), encoding='utf-8') as stream:
        events = [json.loads(line) for line in stream if line.strip()]
    return report, grid_map, paths, telemetry, events


def map_image(grid_map, margin):
    """RGB image: free white, unknown light grey, margin zone pink, occupied black."""
    image = np.ones(grid_map.values.shape + (3,))
    image[grid_map.unknown_mask()] = (0.85, 0.85, 0.85)
    zone = TraversabilityGrid.from_map(grid_map, margin, True, 1.0).blocked_mask
    image[zone] = (1.0, 0.80, 0.80)
    image[grid_map.occupied_mask()] = (0.1, 0.1, 0.1)
    return image


def track(telemetry):
    points = [(float(row['map_x']), float(row['map_y'])) for row in telemetry
              if row['state'] in FLIGHT_STATES and row['map_x']]
    return np.array(points) if points else np.zeros((0, 2))


def stop_points(telemetry, events):
    """Drone position at every replanning trigger."""
    times = [event['time'] for event in events if event['kind'] == 'replan_triggered']
    rows = [row for row in telemetry if row['map_x']]
    points = []
    for time in times:
        row = min(rows, key=lambda r: abs(float(r['time']) - time), default=None)
        if row is not None:
            points.append((float(row['map_x']), float(row['map_y'])))
    return points


def draw(run_dir, out, title=None, zoom=None):
    report, grid_map, paths, telemetry, events = load_run(run_dir)
    parameters = report.get('parameters', {})
    margin = float(parameters.get('map.safety_margin', MARGIN_FALLBACK_M))
    tolerance = float(parameters.get('waypoint.acceptance_tolerance', 0.2))
    extent = (grid_map.origin_x, grid_map.origin_x + grid_map.width * grid_map.resolution,
              grid_map.origin_y, grid_map.origin_y + grid_map.height * grid_map.resolution)
    figure, axis = plt.subplots(figsize=(11, 8))
    axis.imshow(map_image(grid_map, margin), origin='lower', extent=extent,
                interpolation='nearest')
    for obstacle in report.get('obstacles', []):
        (x0, y0), (x1, y1) = obstacle['footprint_map']
        axis.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, fill=False, edgecolor='#d62728',
                                 linewidth=2, hatch='//', zorder=4))
        axis.annotate(obstacle['name'], (x1, y1), color='#d62728', fontsize=9, zorder=5)
    for index, path in enumerate(paths):
        points = np.array(path['points'])
        axis.plot(points[:, 0], points[:, 1], linestyle='-' if index == 0 else '--',
                  color='#1f77b4', linewidth=1.4, alpha=0.9 if index == 0 else 0.6, zorder=3)
    flown = track(telemetry)
    if len(flown):
        axis.plot(flown[:, 0], flown[:, 1], color='#2ca02c', linewidth=2.0, zorder=4)
    targets = report.get('targets', [])
    for index, target in enumerate(targets):
        axis.add_patch(Circle(target, tolerance, fill=False, edgecolor='#ff7f0e', zorder=5))
        axis.plot(*target, marker='x', color='#ff7f0e', markersize=8, zorder=5)
        axis.annotate(f'P{index + 1}', (target[0] + 0.12, target[1] + 0.12),
                      color='#b35900', fontsize=10, zorder=5)
    stops = stop_points(telemetry, events)
    if stops:
        axis.plot(*zip(*stops), linestyle='none', marker='o', markersize=8,
                  markerfacecolor='none', markeredgecolor='#9467bd', markeredgewidth=2,
                  zorder=6)
    legend = [Patch(color=(0.1, 0.1, 0.1), label='occupied (SLAM)'),
              Patch(color=(1.0, 0.8, 0.8), label=f'closer than the margin {margin} m'),
              Patch(color=(0.85, 0.85, 0.85), label='unknown'),
              plt.Line2D([], [], color='#1f77b4', label='planned path (dashed: replans)'),
              plt.Line2D([], [], color='#2ca02c', linewidth=2, label='flown track'),
              plt.Line2D([], [], color='#ff7f0e', marker='x', linestyle='none',
                         label=f'checkpoint, tolerance {tolerance} m')]
    if report.get('obstacles'):
        legend.append(Patch(facecolor='none', edgecolor='#d62728', hatch='//',
                            label='scenario obstacle'))
    if stops:
        legend.append(plt.Line2D([], [], marker='o', linestyle='none', markerfacecolor='none',
                                 markeredgecolor='#9467bd', label='stop / replan'))
    axis.legend(handles=legend, loc='upper right', fontsize=8, framealpha=0.9)
    if zoom is None and len(flown):
        zoom = (flown[:, 0].min() - 1.5, flown[:, 0].max() + 1.5,
                flown[:, 1].min() - 1.5, flown[:, 1].max() + 1.5)
    if zoom is not None:
        axis.set_xlim(zoom[0], zoom[1])
        axis.set_ylim(zoom[2], zoom[3])
    axis.set_aspect('equal')
    axis.set_xlabel('x (map), m')
    axis.set_ylabel('y (map), m')
    metrics = report['metrics']
    axis.set_title(title or f"{report['scenario']} {os.path.basename(run_dir.rstrip('/'))}: "
                   f"{report['final_state']}, replans {metrics['replan_count']}, "
                   f"min LiDAR {metrics['min_obstacle_distance_m']:.2f} m")
    figure.tight_layout()
    os.makedirs(os.path.dirname(out), exist_ok=True)
    figure.savefig(out, dpi=150)
    plt.close(figure)
    return out


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('run_dir')
    parser.add_argument('--out')
    parser.add_argument('--title')
    parser.add_argument('--zoom', nargs=4, type=float)
    args = parser.parse_args()
    run_dir = os.path.abspath(args.run_dir)
    scenario = os.path.basename(os.path.dirname(run_dir))
    out = args.out or os.path.join(REPO_ROOT, 'experiments', 'figures',
                                   f'{scenario}_{os.path.basename(run_dir)}_map.png')
    print(draw(run_dir, out, args.title, args.zoom))


if __name__ == '__main__':
    main()
