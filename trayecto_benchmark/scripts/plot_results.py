#!/usr/bin/env python3
# Copyright (c) 2026 Roberto Raymundo Gomez Vargas. MIT License.
"""Draw the figures of the simulated experiments from results.csv.

    ros2 run trayecto_benchmark plot_results.py results/results.csv --out figures

Points are means over the runs and bars their 95 % bootstrap intervals. The
figures are sized for one column of a two-column paper.
"""

import argparse
import collections
import csv
import os

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

# method: (name in the figure, color, marker, line)
STYLE = {
    'ours': ('Trayecto', '#B8390E', 'o', '-'),
    'node2': ('Node 2 (v3.4.9)', '#3D3D3D', 'X', ':'),
    'fixed_5': ('5 s timeout', '#7FA3BC', 's', '--'),
    'fixed_30': ('30 s timeout', '#4F7FA0', '^', '--'),
    'fixed_60': ('60 s timeout', '#2B5674', 'D', '--'),
    'no_guard': ('Trayecto, no guard', '#4F7FA0', '^', '--'),
}
POSE_ERRORS = {
    'drift:0': 'none', 'drift:0.02': 'drift\n2 cm/s', 'drift:0.05': 'drift\n5 cm/s',
    'jump:0.2': 'jumps\n0.2 m', 'jump:0.5': 'jumps\n0.5 m', 'delay:3': 'late by\n0.3 s',
    'missing:0.3': '30 %\nmissing'}

plt.rcParams.update({
    'font.size': 8, 'axes.labelsize': 8, 'xtick.labelsize': 7, 'ytick.labelsize': 7,
    'legend.fontsize': 7, 'legend.frameon': False, 'axes.spines.top': False,
    'axes.spines.right': False, 'savefig.dpi': 400, 'savefig.bbox': 'tight',
    'pdf.fonttype': 42, 'lines.markersize': 4.5, 'lines.linewidth': 1.3})


class Results:
    """Values of every run, by experiment, scenario, method, LiDAR and metric."""

    def __init__(self, path):
        self.table = collections.defaultdict(list)
        with open(path, encoding='utf-8') as f:
            for r in csv.DictReader(f):
                self.table[r['experiment'], r['scenario'], r['method'], r['lidar'],
                           r['metric']].append(float(r['value']))

    def runs(self, experiment, scenario, method, metric, lidar='1440 rays, 1 cm'):
        """Values of one condition."""
        return np.array(self.table.get((experiment, scenario, method, lidar, metric), []))

    def has(self, experiment):
        """Whether the experiment was run."""
        return any(k[0] == experiment for k in self.table)


def interval(values, rng=np.random.default_rng(1)):
    """Mean and the distances to its 95 % bootstrap interval."""
    mean = values.mean()
    draws = rng.choice(values, (2000, len(values))).mean(axis=1)
    low, high = np.percentile(draws, [2.5, 97.5])
    return mean, max(0.0, mean - low), max(0.0, high - mean)


def points(ax, xs, runs, method, dodge=0.0):
    """One method as means with intervals."""
    name, color, marker, line = STYLE[method]
    pairs = [(x, interval(r)) for x, r in zip(xs, runs) if len(r)]
    if not pairs:
        return
    x = np.array([p[0] for p in pairs], float) * 10 ** dodge
    y, low, high = np.array([p[1] for p in pairs]).T
    ax.errorbar(x, y, yerr=[low, high], label=name, color=color, marker=marker, linestyle=line,
                elinewidth=0.8, capsize=1.5, zorder=4 if method == 'ours' else 3)


def pauses(results, folder):
    """How much of a standing person reaches the static scan."""
    seconds = [1, 5, 10, 30, 60, 120, 300]
    fig, ax = plt.subplots(figsize=(3.4, 2.9), layout='constrained')
    methods = ['node2', 'fixed_5', 'fixed_30', 'fixed_60', 'ours']
    for k, method in enumerate(methods):
        points(ax, seconds, [results.runs('pauses', f'stop:{s}', method, 'leak_paused_pct')
                             for s in seconds], method, dodge=0.012 * (k - 2))
    ax.set_xscale('log')
    ax.set_xticks(seconds, [str(s) for s in seconds])
    ax.minorticks_off()
    ax.set_ylim(-4, 104)
    ax.set_xlabel('Duration of the pause (s)')
    ax.set_ylabel('Returns on the standing person\nleaked into the static scan (%)')
    fig.legend(*ax.get_legend_handles_labels(), loc='upper center', ncol=3,
               bbox_to_anchor=(0.5, 0.0), handlelength=2.4, columnspacing=1.2)
    fig.savefig(os.path.join(folder, 'pauses.png'))


def release(results, folder):
    """A longer timeout protects people but keeps abandoned objects longer."""
    fig, ax = plt.subplots(figsize=(3.4, 2.5), layout='constrained')
    for prefix, name, color, marker, line in (
            ('fixed', 'Fixed timeout', '#4F7FA0', 's', '--'),
            ('ours', 'Trayecto', '#B8390E', 'o', '-')):
        x, y, bars, texts = [], [], [], []
        for proof in ('5', '15', '30', '60'):
            method = 'ours' if (prefix, proof) == ('ours', '60') else f'{prefix}_{proof}'
            cart = results.runs('release', 'cart', method, 'release_s:1')
            leak = results.runs('release', 'stop:120', method, 'leak_paused_pct')
            if not len(cart) or not len(leak):
                continue
            mean, low, high = interval(leak)
            x.append(cart[cart >= 0].mean())
            y.append(mean)
            bars.append((low, high))
            texts.append(proof)
        ax.errorbar(x, y, yerr=np.array(bars).T, label=name, color=color, marker=marker,
                    linestyle=line, elinewidth=0.8, capsize=1.5)
    ax.set_xlim(0, 66)
    ax.set_ylim(-4, 104)
    ax.set_xlabel('Time until an abandoned cart becomes static (s)')
    ax.set_ylabel('Leak of a person who\nstands for 120 s (%)')
    ax.legend(loc='lower left')
    fig.savefig(os.path.join(folder, 'release_tradeoff.png'))


def pose_errors(results, folder):
    """Walls that become dynamic when the robot pose is wrong."""
    fig, ax = plt.subplots(figsize=(3.4, 2.8), layout='constrained')
    floor = 0.01
    methods = ['node2', 'no_guard', 'ours']
    for k, method in enumerate(methods):
        name, color, marker, _ = STYLE[method]
        for i, scenario in enumerate(POSE_ERRORS):
            runs = results.runs('pose', scenario, method, 'structure_as_dynamic_pct')
            if not len(runs):
                continue
            mean, low, high = interval(runs)
            below = mean < floor
            ax.errorbar(
                i + 0.2 * (k - 1), max(mean, floor),
                yerr=None if below else [[min(low, mean - floor)], [high]],
                color=color, marker=marker, linestyle='none', elinewidth=0.8, capsize=1.5,
                markerfacecolor='white' if below else color, label=name if i == 0 else None)
    ax.set_yscale('log')
    ax.set_ylim(0.007, 40)
    ax.set_yticks([0.01, 0.1, 1, 10], ['< 0.01', '0.1', '1', '10'])
    ax.set_xticks(range(len(POSE_ERRORS)), POSE_ERRORS.values())
    ax.set_xlabel('Error of the robot pose')
    ax.set_ylabel('Returns on walls\nlabeled dynamic (%)')
    handles, labels = ax.get_legend_handles_labels()
    handles = [plt.Line2D([], [], color=STYLE[m][1], marker=STYLE[m][2], linestyle='none')
               for m in methods if STYLE[m][0] in labels]
    fig.legend(handles, labels, loc='upper center', ncol=3,
               bbox_to_anchor=(0.5, 0.0), handletextpad=0.3, columnspacing=1.2)
    fig.savefig(os.path.join(folder, 'pose_errors.png'))


def timing(results, folder):
    """Processing time against the number of people and rays (median over the runs)."""
    people = [0, 5, 10, 20]
    fig, ax = plt.subplots(figsize=(3.4, 2.7), layout='constrained')
    for lidar, color, marker in (('1440 rays, 1 cm', '#B8390E', 'o'),
                                 ('720 rays, 3 cm', '#4F7FA0', 's'),
                                 ('360 rays, 3 cm', '#3D3D3D', '^')):
        for metric, line, fill in (('time_mean_ms', '-', color), ('time_p99_ms', ':', 'white')):
            runs = [results.runs('timing', f'crowd:{p}', 'ours', metric, lidar) for p in people]
            y = [np.median(r) for r in runs]  # other programs disturb single runs
            ax.plot(people, y, color=color, marker=marker, linestyle=line, markerfacecolor=fill)
            if metric == 'time_mean_ms':
                ax.plot([], [], color=color, marker=marker, label=lidar.split(',')[0])
    ax.plot([], [], color='#6B6B6B', linestyle='-', label='mean')
    ax.plot([], [], color='#6B6B6B', linestyle=':', label='99th percentile')
    ax.set_xticks(people)
    ax.set_ylim(bottom=0)
    ax.set_xlabel('People around the robot')
    ax.set_ylabel('Processing time per scan (ms)')
    fig.legend(*ax.get_legend_handles_labels(), loc='upper center', ncol=3,
               bbox_to_anchor=(0.5, 0.0))
    fig.savefig(os.path.join(folder, 'timing.png'))


def main():
    """Draw one figure for each experiment that was run."""
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('results', help='results.csv of run_experiments.py')
    parser.add_argument('--out', default='figures')
    args = parser.parse_args()
    results = Results(args.results)
    os.makedirs(args.out, exist_ok=True)
    for name, draw in (('pauses', pauses), ('release', release), ('pose', pose_errors),
                       ('timing', timing)):
        if results.has(name):
            draw(results, args.out)
            plt.close('all')
            print('drawn:', name)


if __name__ == '__main__':
    main()
