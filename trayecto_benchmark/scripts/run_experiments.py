#!/usr/bin/env python3
# Copyright (c) 2026 Roberto Raymundo Gomez Vargas. MIT License.
"""Run the simulated experiments and write one table with all results.

    ros2 run trayecto_benchmark run_experiments.py --out results --seeds 10
    ros2 run trayecto_benchmark run_experiments.py --out results --only pauses,pose
    ros2 run trayecto_benchmark run_experiments.py --out results --node2 filter.py

Writes results.csv (one row per run and metric) and summary.md (mean and
standard deviation over the runs). --node2 adds the earlier Python filter,
which then processes exactly the same scans. plot_results.py draws the figures.
"""

import argparse
import collections
import concurrent.futures
import csv
import itertools
import os
import shutil
import statistics
import subprocess
import sys
import tempfile

DENSE = ('1440 rays, 1 cm', ['--rays', '1440', '--noise', '0.01'])
MEDIUM = ('720 rays, 3 cm', ['--rays', '720', '--noise', '0.03'])
COARSE = ('360 rays, 3 cm', ['--rays', '360', '--noise', '0.03'])

FIXED = ['fixed_5', 'fixed_30', 'fixed_60']

# name: (scenarios, methods, LiDARs, metrics shown in the summary)
EXPERIMENTS = {
    'pauses': (
        ['stop:1', 'stop:5', 'stop:10', 'stop:30', 'stop:60', 'stop:120', 'stop:300'],
        ['raw', 'node2', *FIXED, 'ours'], [DENSE],
        ['leak_moving_pct', 'leak_paused_pct', 'state_accuracy_pct', 'identity_kept_pct']),
    'release': (
        ['cart', 'cart_moving_robot', 'stop:120'],
        ['node2', 'fixed_5', 'fixed_15', 'fixed_30', 'fixed_60', 'ours_15', 'ours_30', 'ours'],
        [DENSE],
        ['release_s:1', 'leak_paused_pct']),
    'people': (
        ['crossing:0.5', 'crossing:1.0', 'together:0.5', 'together:0.8', 'together:1.2',
         'side_by_side:0.5', 'side_by_side:0.8', 'occlusion', 'groups'],
        ['node2', 'no_split', 'ours'], [DENSE],
        ['leak_pct', 'mota_pct', 'idf1_pct', 'id_switches', 'identity_kept_pct',
         'velocity_rmse_mps', 'direction_error_deg', 'time_to_zero_s']),
    'pose': (
        ['drift:0', 'drift:0.02', 'drift:0.05', 'jump:0.2', 'jump:0.5', 'delay:3',
         'missing:0.3', 'corridor:0.3'],
        ['node2', 'no_guard', 'ours'], [DENSE],
        ['leak_pct', 'structure_as_dynamic_pct', 'structure_pending_pct', 'idf1_pct',
         'identity_kept_pct']),
    'ablation': (
        ['stop:10', 'stop:120', 'cart', 'together:0.5', 'jump:0.5', 'tour'],
        ['no_memory', 'no_release', 'no_life', 'no_guard', 'no_split', 'ours'], [DENSE],
        ['leak_pct', 'structure_as_dynamic_pct', 'idf1_pct', 'release_s:1']),
    'lidar': (
        ['stop:10', 'stop:120', 'cart', 'together:0.5', 'jump:0.5', 'tour'],
        ['ours'], [DENSE, MEDIUM, COARSE],
        ['leak_pct', 'structure_as_dynamic_pct', 'idf1_pct', 'release_s:1']),
    'exploration': (
        ['tour', 'tour_empty', 'standing_start'],
        ['node2', 'ours'], [DENSE],
        ['leak_moving_pct', 'leak_paused_pct', 'structure_as_dynamic_pct', 'wall_delay_mean_s',
         'idf1_pct']),
    'crowds': (
        ['crowd:5', 'crowd:10', 'crowd:20'],
        ['node2', 'ours'], [DENSE],
        ['leak_pct', 'mota_pct', 'idf1_pct', 'id_switches']),
}

# Timing runs alone, one process at a time, after everything else.
TIMING_SCENARIOS = ['crowd:0', 'crowd:5', 'crowd:10', 'crowd:20']
TIMING_METRICS = ['time_mean_ms', 'time_p99_ms', 'time_max_ms']


def find_bench(given):
    """Locate the trayecto_bench executable."""
    if given:
        return given
    beside = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'trayecto_bench')
    if os.path.exists(beside):
        return beside
    found = shutil.which('trayecto_bench')
    if found:
        return found
    sys.exit('trayecto_bench not found: build and source the workspace, or use --bench')


def parse_rows(text, experiment, lidar):
    """Turn the output of trayecto_bench into rows of the result table."""
    rows = []
    for line in text.splitlines():
        parts = line.split(',')
        if len(parts) == 5 and parts[0] != 'scenario':
            scenario, method, seed, metric, value = parts
            rows.append([experiment, scenario, method, lidar, seed, metric, value])
    return rows


def run_one(bench, node2, experiment, scenario, method, lidar, seed):
    """One repetition of one method in one scenario."""
    name, options = lidar
    common = ['--scenario', scenario, '--seed', str(seed), '--method', method, *options]
    if method != 'node2':
        result = subprocess.run(
            [bench, 'run', *common], capture_output=True, text=True, check=True)
        return parse_rows(result.stdout, experiment, name)
    adapter = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'run_node2.py')
    with tempfile.TemporaryDirectory() as folder:
        scans, output = os.path.join(folder, 'scans'), os.path.join(folder, 'output')
        subprocess.run([bench, 'dump', *common, '--out', scans], check=True)
        subprocess.run([sys.executable, adapter, '--node', node2, scans, output], check=True)
        result = subprocess.run(
            [bench, 'score', *common, '--in', output], capture_output=True, text=True, check=True)
    # Node 2 has no paused state, so its state accuracy means nothing.
    return [r for r in parse_rows(result.stdout, experiment, name)
            if r[5] != 'state_accuracy_pct']


def cell(values, metric):
    """Mean and standard deviation; release times also say how many never came."""
    if not values:
        return ''
    if metric.startswith('release_s'):
        released = [v for v in values if v >= 0.0]
        if not released:
            return 'never'
        text = f'{statistics.mean(released):.1f}'
        missing = len(values) - len(released)
        return text + (f' ({missing} of {len(values)} never)' if missing else '')
    spread = statistics.stdev(values) if len(values) > 1 else 0.0
    return f'{statistics.mean(values):.2f} ± {spread:.2f}'


def summarize(rows, path, seeds):
    """Write one Markdown table per experiment."""
    table = collections.defaultdict(list)
    for experiment, scenario, method, lidar, _, metric, value in rows:
        table[experiment, scenario, method, lidar, metric].append(float(value))
    metrics_of = {name: e[3] for name, e in EXPERIMENTS.items()}
    metrics_of['timing'] = TIMING_METRICS
    with open(path, 'w', encoding='utf-8') as out:
        out.write(f'# Results\n\nSimulation, {seeds} runs per condition, '
                  'mean ± standard deviation. docs/EXPERIMENTS.md defines the metrics.\n')
        for experiment, metrics in metrics_of.items():
            conditions = list(dict.fromkeys(
                (k[1], k[2], k[3]) for k in table if k[0] == experiment))
            if not conditions:
                continue
            out.write(f'\n## {experiment}\n\n| scenario | method | LiDAR | '
                      + ' | '.join(metrics) + ' |\n|' + '---|' * (3 + len(metrics)) + '\n')
            for scenario, method, lidar in conditions:
                values = [cell(table.get((experiment, scenario, method, lidar, m)), m)
                          for m in metrics]
                out.write(f'| {scenario} | {method} | {lidar} | ' + ' | '.join(values) + ' |\n')


def main():
    """Run what was asked for."""
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('--out', required=True, help='folder for the results')
    parser.add_argument('--seeds', type=int, default=10, help='runs per condition')
    parser.add_argument('--only', help='experiments to run, separated by commas: '
                        + ', '.join([*EXPERIMENTS, 'timing']))
    parser.add_argument('--node2', help='source file of the earlier Python filter')
    parser.add_argument('--bench', help='path of trayecto_bench')
    parser.add_argument('--jobs', type=int, default=max(1, (os.cpu_count() or 2)))
    args = parser.parse_args()
    bench = find_bench(args.bench)
    wanted = args.only.split(',') if args.only else [*EXPERIMENTS, 'timing']
    unknown = set(wanted) - {*EXPERIMENTS, 'timing'}
    if unknown:
        parser.error('unknown experiments: ' + ', '.join(sorted(unknown)))

    tasks = []
    for name in wanted:
        if name == 'timing':
            continue
        scenarios, methods, lidars, _ = EXPERIMENTS[name]
        for scenario, method, lidar in itertools.product(scenarios, methods, lidars):
            if method == 'node2' and not args.node2:
                continue
            tasks += [(bench, args.node2, name, scenario, method, lidar, seed)
                      for seed in range(1, args.seeds + 1)]

    rows = []
    with concurrent.futures.ThreadPoolExecutor(args.jobs) as pool:
        for done, result in enumerate(pool.map(lambda t: run_one(*t), tasks), 1):
            rows += result
            if done % 50 == 0 or done == len(tasks):
                print(f'{done} of {len(tasks)} runs', flush=True)

    if 'timing' in wanted:
        methods = ['node2', 'ours'] if args.node2 else ['ours']
        for scenario, method, lidar in itertools.product(
                TIMING_SCENARIOS, methods, [COARSE, MEDIUM, DENSE]):
            for seed in range(1, min(args.seeds, 5) + 1):
                rows += run_one(bench, args.node2, 'timing', scenario, method, lidar, seed)
        print('timing done', flush=True)

    os.makedirs(args.out, exist_ok=True)
    with open(os.path.join(args.out, 'results.csv'), 'w', newline='', encoding='utf-8') as f:
        writer = csv.writer(f)
        writer.writerow(['experiment', 'scenario', 'method', 'lidar', 'seed', 'metric', 'value'])
        writer.writerows(rows)
    summarize(rows, os.path.join(args.out, 'summary.md'), args.seeds)
    print('written to', args.out)


if __name__ == '__main__':
    main()
