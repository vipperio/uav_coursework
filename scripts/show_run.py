#!/usr/bin/env python3
"""Print the key metrics and events of one mission run (for the defense video).

Usage, from the repository root:
    python3 scripts/show_run.py                          # newest run of experiments/t4_...
    python3 scripts/show_run.py experiments/t2_route     # newest run in that directory
    python3 scripts/show_run.py RUN_DIRECTORY            # one run (e.g. printed by demo_t4.sh)
"""
import json
import os
import sys

KEYS = (
    ('success', 'місію виконано'),
    ('waypoints_reached', 'досягнуто точок'),
    ('replan_count', 'перебудов шляху'),
    ('mission_duration_s', 'тривалість місії, с (час симуляції)'),
    ('mean_waypoint_error_m', 'середня похибка точки, м'),
    ('max_waypoint_error_m', 'максимальна похибка точки, м'),
    ('min_obstacle_distance_m', 'мінімальна відстань LiDAR, м'),
    ('planning_time_total_ms', 'сумарний час планування, мс'),
    ('expanded_cells_total', 'розгорнуто клітин'),
)
EVENTS = ('state_changed', 'obstacle_created', 'path_blocked', 'replan_triggered',
          'obstacle_on_map', 'waypoint_reached', 'waypoint_skipped', 'goal_moved',
          'critical_distance', 'failsafe', 'mission_finished')


def run_directory(arg):
    if os.path.isfile(os.path.join(arg, 'metrics.json')):
        return arg
    runs = sorted(d for d in os.listdir(arg) if os.path.isdir(os.path.join(arg, d)))
    if not runs:
        sys.exit(f'no runs in {arg}')
    return os.path.join(arg, runs[-1])


def main():
    run = run_directory(sys.argv[1] if len(sys.argv) > 1
                        else os.path.join('experiments', 't4_dynamic_obstacle'))
    with open(os.path.join(run, 'metrics.json'), encoding='utf-8') as stream:
        data = json.load(stream)
    metrics = data['metrics']
    print(f'Запуск: {run}')
    print(f'Файли журналу: {", ".join(sorted(os.listdir(run)))}')
    print(f'Кінцевий стан: {data["final_state"]} ({data["final_reason"]})')
    for key, label in KEYS:
        value = metrics.get(key)
        if isinstance(value, float):
            value = round(value, 3)
        print(f'  {label:40} {value}')
    for obstacle in data.get('obstacles', []):
        delay = obstacle.get('map_delay_s')
        shown = 'не з\'явилась' if delay is None else f'{delay:.1f} с'
        print(f'  перешкода {obstacle["name"]} на карті SLAM через {shown}')
    print('Ключові події (час симуляції, с):')
    with open(os.path.join(run, 'events.jsonl'), encoding='utf-8') as stream:
        for line in stream:
            event = json.loads(line)
            if event['kind'] not in EVENTS:
                continue
            if event['kind'] == 'state_changed':
                text = f'{event["previous"]} -> {event["state"]}: {event.get("reason", "")}'
            else:
                details = {k: v for k, v in event.items() if k not in ('source', 'kind', 'time')}
                text = f'{event["kind"]} {details}'
            print(f'  {event["time"]:7.1f}  {text[:110]}')


if __name__ == '__main__':
    main()
