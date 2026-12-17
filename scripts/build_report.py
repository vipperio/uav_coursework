#!/usr/bin/env python3
"""Summary tables (CSV) and plots (PNG) of all runs, built only from the run journals.

Reads experiments/<scenario>/<run>/{metrics.json, events.jsonl, telemetry.csv} and writes
  experiments/summary/runs_main.csv        T1-T5, one row per run (table 7 metrics)
  experiments/summary/runs_emergency.csv   emergency scenarios (FR-12), separate group
  experiments/summary/t5_tolerance.csv     T5: mean and spread over the runs per value
  experiments/summary/summary.json         all of the above plus per-scenario aggregates
                                           (source of the tables of the explanatory note)
  experiments/figures/t5_*.png             T5 plots: metric vs tolerance (mean, min-max)
Failed runs are kept and marked with the reason. Run directories are never modified.

Usage: python3 scripts/build_report.py [--root experiments]
"""

import argparse
import csv
import glob
import json
import math
import os
import statistics

import matplotlib
import yaml
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SCENARIO_DIR = os.path.join(REPO_ROOT, 'src', 'uav_mission', 'config', 'scenarios')
OUTPUT_DIRECTORIES = ('summary', 'figures')
# Demonstration runs kept for the note (obstacle on legs 2-5), not part of the T1-T5 tables.
SEPARATE_DIRECTORIES = ('leg_obstacles',)
STUDIED_PARAMETER = 'waypoint.acceptance_tolerance'
LANDING_STATES = ('landing', 'failsafe_landing')
# Emergency scenarios succeed when the vehicle ends in a safe state, not the mission.
EXPECTED_OUTCOME = {
    'e1_no_path': 'failsafe landing after the replanning timeout',
    'e2_lidar_loss': 'failsafe landing after the scan is lost',
    'e3_odometry_loss': 'failsafe landing after odometry is lost',
    'e4_critical_distance': 'stop and replan, no motion toward the obstacle',
}
MAIN_COLUMNS = (
    'code', 'scenario', 'run', 'variant', 'tolerance_m', 'obstacle_world', 'result', 'reason',
    'waypoints_reached', 'error_p1_m', 'error_p2_m', 'error_p3_m', 'error_p4_m',
    'error_p5_m', 'error_mean_m', 'error_max_m', 'planned_length_m', 'travelled_m',
    'planning_time_ms', 'expanded_cells', 'replans', 'straight_moves', 'diagonal_moves',
    'turns', 'duration_s', 'min_lidar_m', 'obstacle_on_map_delay_s',
    'obstacle_to_stop_s', 'commands_after_landing_s')
EMERGENCY_COLUMNS = (
    'code', 'scenario', 'run', 'expected', 'final_state', 'reason', 'safe_state',
    'trigger_time_s', 'reaction_time_s', 'waypoints_reached', 'replans', 'min_lidar_m',
    'duration_s', 'landing_started_s', 'commands_after_landing_s')
T5_METRICS = (('error_mean_m', 'Mean checkpoint error, m'),
              ('duration_s', 'Mission duration, s'),
              ('travelled_m', 'Travelled distance, m'))


def scenario_code(scenario):
    """t3_static_obstacle -> T3, e2_lidar_loss -> E2."""
    head = scenario.split('_', 1)[0]
    return head.upper() if head[:1] in 'te' and head[1:].isdigit() else scenario


def scenario_obstacles(scenario):
    """Obstacle coordinates of the scenario file, [(x, y), ...] (empty without obstacles)."""
    path = os.path.join(SCENARIO_DIR, f'{scenario}.yaml')
    if not os.path.exists(path):
        return []
    with open(path, encoding='utf-8') as stream:
        document = yaml.safe_load(stream)
    section = document['/**']['ros__parameters'].get('obstacles', {})
    return list(zip(section.get('x', []), section.get('y', [])))


def read_events(run_dir):
    path = os.path.join(run_dir, 'events.jsonl')
    if not os.path.exists(path):
        return []
    with open(path, encoding='utf-8') as stream:
        return [json.loads(line) for line in stream if line.strip()]


def last_command_time(run_dir):
    path = os.path.join(run_dir, 'telemetry.csv')
    if not os.path.exists(path):
        return None
    with open(path, encoding='utf-8') as stream:
        times = [float(row['cmd_time']) for row in csv.DictReader(stream)
                 if row.get('cmd_time')]
    return max(times) if times else None


def first_time(events, predicate):
    return next((event['time'] for event in events if predicate(event)), None)


def landing_start(events):
    return first_time(events, lambda e: e['kind'] == 'state_changed'
                      and e.get('state') in LANDING_STATES)


def commands_after(run_dir, start):
    """Seconds between the landing start and the last velocity command (<= 0: none after)."""
    last = last_command_time(run_dir)
    if start is None or last is None:
        return None
    return last - start


def obstacle_reaction(events):
    """(obstacle requested, first stop/replan after it) times for dynamic obstacles."""
    requested = first_time(events, lambda e: e['kind'] == 'obstacle_requested')
    if requested is None:
        return None, None
    reaction = first_time(events, lambda e: e['time'] >= requested and e['kind'] in (
        'replan_triggered', 'failsafe'))
    return requested, reaction


def run_row(run_dir):
    with open(os.path.join(run_dir, 'metrics.json'), encoding='utf-8') as stream:
        report = json.load(stream)
    metrics = report['metrics']
    parameters = report.get('parameters', {})
    events = read_events(run_dir)
    errors = [record['error'] for record in metrics['waypoint_errors']]
    requested, reaction = obstacle_reaction(events)
    obstacles = report.get('obstacles', [])
    map_delays = [o['map_delay_s'] for o in obstacles if o.get('map_delay_s') is not None]
    obstacle = None
    variant = 'default'
    if 'obstacles.x' in parameters:
        coordinates = list(zip(parameters['obstacles.x'], parameters['obstacles.y']))
        obstacle = '; '.join(f'({x}; {y})' for x, y in coordinates)
        if coordinates != scenario_obstacles(report['scenario']):
            variant = 'custom ' + obstacle
    start = landing_start(events)
    row = {
        'scenario': report['scenario'], 'code': scenario_code(report['scenario']),
        'run': os.path.basename(os.path.normpath(run_dir)), 'variant': variant,
        'plans': metrics.get('plans', []), 'targets': report.get('targets', []),
        'obstacles': obstacles, 'ready_for_mission': report.get('ready_for_mission'),
        'tolerance_m': parameters.get(STUDIED_PARAMETER),
        'obstacle_world': obstacle,
        'final_state': report['final_state'], 'reason': report['final_reason'],
        'result': 'success' if metrics['success'] else 'failure',
        'waypoints_reached': len(errors),
        'error_mean_m': statistics.mean(errors) if errors else None,
        'error_max_m': max(errors) if errors else None,
        'planned_length_m': metrics['planned_path_length_m'],
        'travelled_m': metrics['travelled_distance_m'],
        'planning_time_ms': metrics['planning_time_total_ms'],
        'expanded_cells': metrics['expanded_cells_total'],
        'replans': metrics['replan_count'],
        'straight_moves': metrics['straight_moves'],
        'diagonal_moves': metrics['diagonal_moves'], 'turns': metrics['turn_count'],
        'duration_s': metrics['mission_duration_s'],
        'min_lidar_m': metrics['min_obstacle_distance_m'],
        'obstacle_on_map_delay_s': min(map_delays) if map_delays else None,
        'obstacle_to_stop_s': (None if requested is None or reaction is None
                               else reaction - requested),
        'landing_started_s': start,
        'commands_after_landing_s': commands_after(run_dir, start),
    }
    for index in range(5):
        row[f'error_p{index + 1}_m'] = errors[index] if index < len(errors) else None
    if row['code'].startswith('E'):
        row.update(emergency_fields(row, events))
    elif row['code'] == 'T1':
        row['result'] = 'success' if report.get('ready_for_mission') and (
            report['final_state'] == 'completed') else 'failure'
    return row


def emergency_fields(row, events):
    trigger = first_time(events, lambda e: e['kind'] in ('obstacle_requested',
                                                         'sensor_dropout'))
    if row['scenario'] == 'e1_no_path':
        trigger = first_time(events, lambda e: e['kind'] == 'failed'
                             and e.get('source') == 'planner')
    reaction = None
    if trigger is not None:
        # critical_distance: E4's own reaction - the hovering drone is told not to move
        # toward the box; a replan may come much later or not at all
        reaction = first_time(events, lambda e: e['time'] >= trigger and e['kind'] in (
            'replan_triggered', 'failsafe', 'waiting_for_replan', 'critical_distance'))
    stopped = row['commands_after_landing_s'] is None or row['commands_after_landing_s'] <= 0.2
    landed = row['final_state'] in ('completed', 'failed') and 'disarmed' in row['reason']
    return {'expected': EXPECTED_OUTCOME.get(row['scenario'], ''),
            'trigger_time_s': trigger,
            'reaction_time_s': None if trigger is None or reaction is None
            else reaction - trigger,
            'safe_state': 'yes' if landed and stopped else 'no'}


def collect(root):
    rows = []
    for metrics_path in sorted(glob.glob(os.path.join(root, '*', '*', 'metrics.json'))):
        scenario_dir = os.path.basename(os.path.dirname(os.path.dirname(metrics_path)))
        if scenario_dir in OUTPUT_DIRECTORIES + SEPARATE_DIRECTORIES:
            continue
        rows.append(run_row(os.path.dirname(metrics_path)))
    return rows


def formatted(value):
    if isinstance(value, float):
        return f'{value:.3f}' if math.isfinite(value) else ''
    return '' if value is None else value


def write_csv(path, rows, columns):
    with open(path, 'w', encoding='utf-8', newline='') as stream:
        writer = csv.writer(stream)
        writer.writerow(columns)
        for row in rows:
            writer.writerow([formatted(row.get(column)) for column in columns])


def t5_summary(rows):
    """Per tolerance value: number of runs, successes, mean / min / max of the metrics."""
    by_value = {}
    for row in rows:
        if row['code'] == 'T5' and row['tolerance_m'] is not None:
            by_value.setdefault(float(row['tolerance_m']), []).append(row)
    summary = []
    for value in sorted(by_value):
        group = by_value[value]
        entry = {'tolerance_m': value, 'runs': len(group),
                 'successes': sum(row['result'] == 'success' for row in group)}
        for key in ('error_mean_m', 'error_max_m', 'duration_s', 'travelled_m',
                    'planned_length_m', 'planning_time_ms', 'expanded_cells', 'replans',
                    'min_lidar_m'):
            values = [row[key] for row in group if row[key] is not None]
            entry[f'{key}_mean'] = statistics.mean(values) if values else None
            entry[f'{key}_std'] = statistics.stdev(values) if len(values) > 1 else None
            entry[f'{key}_min'] = min(values) if values else None
            entry[f'{key}_max'] = max(values) if values else None
        summary.append(entry)
    return summary


AGGREGATED = ('error_mean_m', 'error_max_m', 'planned_length_m', 'travelled_m',
              'planning_time_ms', 'expanded_cells', 'replans', 'straight_moves',
              'diagonal_moves', 'turns', 'duration_s', 'min_lidar_m',
              'obstacle_on_map_delay_s', 'obstacle_to_stop_s', 'commands_after_landing_s')


def scenario_summary(rows):
    """Per scenario and variant: runs, successes, mean / min / max of the metrics."""
    groups = {}
    for row in rows:
        groups.setdefault((row['code'], row['scenario'], row['variant']), []).append(row)
    summary = []
    for (code, scenario, variant), group in sorted(groups.items()):
        entry = {'code': code, 'scenario': scenario, 'variant': variant, 'runs': len(group),
                 'successes': sum(row['result'] == 'success' for row in group),
                 'safe_states': sum(row.get('safe_state') == 'yes' for row in group)}
        for key in AGGREGATED:
            values = [row[key] for row in group if row.get(key) is not None]
            entry[key] = {'mean': statistics.mean(values) if values else None,
                          'min': min(values) if values else None,
                          'max': max(values) if values else None}
        summary.append(entry)
    return summary


def plot_t5(summary, rows, figures_dir):
    """One PNG per metric and a combined one: runs as points, mean with min-max bars."""
    if not summary:
        return []
    paths = []
    figure, axes = plt.subplots(1, len(T5_METRICS), figsize=(13, 4))
    for axis, (key, label) in zip(axes, T5_METRICS):
        draw_t5_metric(axis, summary, rows, key, label)
    figure.suptitle('T5: waypoint acceptance tolerance (3 runs per value, mean and min-max)')
    figure.tight_layout()
    paths.append(os.path.join(figures_dir, 't5_tolerance_summary.png'))
    figure.savefig(paths[-1], dpi=150)
    plt.close(figure)
    for key, label in T5_METRICS:
        figure, axis = plt.subplots(figsize=(5, 4))
        draw_t5_metric(axis, summary, rows, key, label)
        figure.tight_layout()
        paths.append(os.path.join(figures_dir, f't5_{key}.png'))
        figure.savefig(paths[-1], dpi=150)
        plt.close(figure)
    return paths


def draw_t5_metric(axis, summary, rows, key, label):
    values = [entry['tolerance_m'] for entry in summary]
    means = [entry[f'{key}_mean'] for entry in summary]
    lower = [entry[f'{key}_mean'] - entry[f'{key}_min'] for entry in summary]
    upper = [entry[f'{key}_max'] - entry[f'{key}_mean'] for entry in summary]
    runs = [(float(row['tolerance_m']), row[key]) for row in rows
            if row['code'] == 'T5' and row[key] is not None]
    axis.scatter([run[0] for run in runs], [run[1] for run in runs], s=14, color='#9aa5b1',
                 label='runs', zorder=2)
    axis.errorbar(values, means, yerr=[lower, upper], color='#1f5aa6', marker='o',
                  capsize=4, linewidth=1.5, label='mean, min-max', zorder=3)
    if key == 'error_mean_m':
        axis.plot(values, values, linestyle='--', color='#c0392b', linewidth=1,
                  label='tolerance')
    axis.set_xticks(values)
    axis.set_xlabel('Acceptance tolerance, m')
    axis.set_ylabel(label)
    axis.grid(True, linewidth=0.3)
    axis.legend(fontsize=8)


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('--root', default=os.path.join(REPO_ROOT, 'experiments'))
    args = parser.parse_args()
    rows = collect(args.root)
    summary_dir = os.path.join(args.root, 'summary')
    figures_dir = os.path.join(args.root, 'figures')
    os.makedirs(summary_dir, exist_ok=True)
    os.makedirs(figures_dir, exist_ok=True)
    main_rows = [row for row in rows if not row['code'].startswith('E')]
    emergency_rows = [row for row in rows if row['code'].startswith('E')]
    write_csv(os.path.join(summary_dir, 'runs_main.csv'), main_rows, MAIN_COLUMNS)
    write_csv(os.path.join(summary_dir, 'runs_emergency.csv'), emergency_rows,
              EMERGENCY_COLUMNS)
    summary = t5_summary(main_rows)
    if summary:
        write_csv(os.path.join(summary_dir, 't5_tolerance.csv'), summary, list(summary[0]))
    plots = plot_t5(summary, main_rows, figures_dir)
    with open(os.path.join(summary_dir, 'summary.json'), 'w', encoding='utf-8') as stream:
        json.dump({'main_runs': main_rows, 'emergency_runs': emergency_rows,
                   'scenarios': scenario_summary(rows), 't5_tolerance': summary},
                  stream, indent=1)
    print(f'{len(main_rows)} main runs, {len(emergency_rows)} emergency runs -> '
          f'{summary_dir}; plots: {", ".join(os.path.basename(p) for p in plots) or "none"}')


if __name__ == '__main__':
    main()
