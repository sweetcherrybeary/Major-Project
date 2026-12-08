#!/usr/bin/env python3
"""
Statistics and figures for the tour experiments (work package A6).

Reads results/runs.csv (from tools/run_experiments.py) and writes:

    results/summary.csv          one row per budget and policy
    results/summary.md           tables and paired tests, ready for the report
    results/fig_on_time.png      on-time % by budget and policy
    results/fig_value.png        value delivered by budget and policy
    results/fig_timeline.png     one tour per policy on the same seed
    results/fig_planning.png     scheduler planning time per call

Paired tests, by seed: exact McNemar test for the on-time proportion,
Wilcoxon signed-rank test (normal approximation, ties corrected) for value,
and a bootstrap 95% CI for the mean value difference. No SciPy needed.

Usage (from the package folder):

    python3 tools/analyze.py
    python3 tools/analyze.py --results results --timeline-budget 30
"""

import argparse
import csv
import json
import math
from pathlib import Path
import random
import statistics
import sys

PACKAGE_DIR = Path(__file__).resolve().parent.parent

# Colors: categorical slots 1-2 for the two policies, recessive chrome.
COLORS = {'adaptive': '#257de0', 'fixed': '#f47230'}
INK = '#191919'
INK_2 = '#666666'
GRID = '#e7e7e7'
AXIS = '#c2c2c2'
TIMELINE_COLORS = {
    'drive': ('#c2c2c2', 'driving'),
    'slow': ('#f2a600', 'slowed (crowd or delay)'),
    'stuck': ('#ee7fac', 'stuck at a blockage'),
    'talk_core': ('#00b894', 'core talk'),
    'talk_full': ('#6a4ce2', 'full talk'),
}


def load_rows(path):
    """Read runs.csv with numbers and booleans converted."""
    rows = []
    with open(path, encoding='utf-8') as f:
        for r in csv.DictReader(f):
            for key in ('budget_min', 'finish_s', 'value', 'planned_value',
                        'max_planning_ms', 'mean_planning_ms'):
                r[key] = float(r[key])
            for key in ('seed', 'stops_visited', 'full_talks', 'replans', 'blocks_met'):
                r[key] = int(r[key])
            for key in ('on_time', 'required_visited'):
                r[key] = r[key] == 'True'
            rows.append(r)
    return rows


def mcnemar_exact(b, c):
    """Two-sided exact McNemar p-value for discordant counts b and c."""
    n = b + c
    if n == 0:
        return 1.0
    k = min(b, c)
    tail = sum(math.comb(n, i) for i in range(k + 1)) / 2.0 ** n
    return min(1.0, 2.0 * tail)


def wilcoxon_signed_rank(diffs):
    """Return (W+, z, two-sided p) using the normal approximation with tie correction."""
    d = [x for x in diffs if abs(x) > 1e-9]
    n = len(d)
    if n == 0:
        return 0.0, 0.0, 1.0
    order = sorted(range(n), key=lambda i: abs(d[i]))
    ranks = [0.0] * n
    ties = []
    i = 0
    while i < n:
        j = i
        while j + 1 < n and abs(abs(d[order[j + 1]]) - abs(d[order[i]])) < 1e-9:
            j += 1
        rank = (i + j) / 2.0 + 1.0
        for k in range(i, j + 1):
            ranks[order[k]] = rank
        ties.append(j - i + 1)
        i = j + 1
    w_plus = sum(r for r, x in zip(ranks, d) if x > 0)
    mean = n * (n + 1) / 4.0
    var = n * (n + 1) * (2 * n + 1) / 24.0 - sum(t ** 3 - t for t in ties) / 48.0
    if var <= 0:
        return w_plus, 0.0, 1.0
    z = (w_plus - mean - math.copysign(0.5, w_plus - mean)) / math.sqrt(var)
    p = math.erfc(abs(z) / math.sqrt(2.0))
    return w_plus, z, min(1.0, p)


def bootstrap_ci(diffs, n_boot=10000, seed=0):
    """Return the 95% bootstrap CI of the mean of ``diffs``."""
    rng = random.Random(seed)
    n = len(diffs)
    means = sorted(sum(rng.choice(diffs) for _ in range(n)) / n for _ in range(n_boot))
    return means[int(0.025 * n_boot)], means[int(0.975 * n_boot) - 1]


def summarize(rows):
    """Return per-(budget, policy) summaries and per-budget paired tests."""
    budgets = sorted({r['budget_min'] for r in rows})
    policies = sorted({r['policy'] for r in rows})
    summary = []
    tests = []
    for b in budgets:
        for p in policies:
            g = [r for r in rows if r['budget_min'] == b and r['policy'] == p]
            if not g:
                continue
            values = [r['value'] for r in g]
            finishes = [r['finish_s'] / 60.0 for r in g if math.isfinite(r['finish_s'])]
            summary.append({
                'budget_min': b, 'policy': p, 'n': len(g),
                'on_time_pct': 100.0 * sum(r['on_time'] for r in g) / len(g),
                'value_mean': statistics.mean(values),
                'value_sd': statistics.stdev(values) if len(values) > 1 else 0.0,
                'required_pct': 100.0 * sum(r['required_visited'] for r in g) / len(g),
                'finish_min_mean': statistics.mean(finishes) if finishes else math.nan,
                'late_min_mean': statistics.mean(
                    [max(0.0, f - b) for f in finishes]) if finishes else math.nan,
                'replans_mean': statistics.mean(r['replans'] for r in g),
                'planning_ms_mean': statistics.mean(r['mean_planning_ms'] for r in g),
                'planning_ms_max': max(r['max_planning_ms'] for r in g),
            })
        if {'fixed', 'adaptive'} <= set(policies):
            fixed = {r['seed']: r for r in rows if r['budget_min'] == b and r['policy'] == 'fixed'}
            adapt = {r['seed']: r for r in rows
                     if r['budget_min'] == b and r['policy'] == 'adaptive'}
            seeds = sorted(set(fixed) & set(adapt))
            b_only = sum(adapt[s]['on_time'] and not fixed[s]['on_time'] for s in seeds)
            c_only = sum(fixed[s]['on_time'] and not adapt[s]['on_time'] for s in seeds)
            diffs = [adapt[s]['value'] - fixed[s]['value'] for s in seeds]
            _, z, p_w = wilcoxon_signed_rank(diffs)
            lo, hi = bootstrap_ci(diffs)
            tests.append({
                'budget_min': b, 'pairs': len(seeds),
                'adaptive_only_on_time': b_only, 'fixed_only_on_time': c_only,
                'mcnemar_p': mcnemar_exact(b_only, c_only),
                'value_diff_mean': statistics.mean(diffs), 'value_diff_ci_lo': lo,
                'value_diff_ci_hi': hi, 'wilcoxon_z': z, 'wilcoxon_p': p_w,
            })
    return summary, tests


def write_markdown(path, summary, tests, n_rows):
    """Write the summary tables as Markdown."""
    lines = [f'# Experiment results ({n_rows} tours)', '',
             '| Budget (min) | Policy | n | On time | Value (mean ± SD) | Required stops | '
             'Late by (min, mean) | Replans | Planning ms (mean / max) |',
             '| --- | --- | --- | --- | --- | --- | --- | --- | --- |']
    for s in summary:
        lines.append(
            f"| {s['budget_min']:g} | {s['policy']} | {s['n']} | {s['on_time_pct']:.0f}% | "
            f"{s['value_mean']:.1f} ± {s['value_sd']:.1f} | {s['required_pct']:.0f}% | "
            f"{s['late_min_mean']:.2f} | {s['replans_mean']:.1f} | "
            f"{s['planning_ms_mean']:.1f} / {s['planning_ms_max']:.0f} |")
    lines += ['', '## Paired tests (adaptive vs fixed, same seeds)', '',
              '| Budget (min) | Pairs | Only adaptive on time | Only fixed on time | '
              'McNemar p | Value diff (mean, 95% CI) | Wilcoxon z | Wilcoxon p |',
              '| --- | --- | --- | --- | --- | --- | --- | --- |']
    for t in tests:
        lines.append(
            f"| {t['budget_min']:g} | {t['pairs']} | {t['adaptive_only_on_time']} | "
            f"{t['fixed_only_on_time']} | {t['mcnemar_p']:.4f} | "
            f"{t['value_diff_mean']:+.2f} [{t['value_diff_ci_lo']:+.2f}, "
            f"{t['value_diff_ci_hi']:+.2f}] | {t['wilcoxon_z']:.2f} | {t['wilcoxon_p']:.4f} |")
    lines += ['', 'Value counts only talks finished before the deadline; a full talk '
              'adds 50% of the stop value. On time = back at the entrance by the deadline.']
    Path(path).write_text('\n'.join(lines) + '\n', encoding='utf-8')


def _style(ax):
    """Apply recessive chrome to an axis."""
    for side in ('top', 'right'):
        ax.spines[side].set_visible(False)
    for side in ('left', 'bottom'):
        ax.spines[side].set_color(AXIS)
    ax.tick_params(colors=INK_2, labelsize=9)
    ax.yaxis.grid(True, color=GRID, linewidth=0.8)
    ax.set_axisbelow(True)


def make_figures(rows, summary, results_dir, timeline_budget):
    """Draw the four report figures (needs matplotlib)."""
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    budgets = sorted({s['budget_min'] for s in summary})
    policies = [p for p in ('fixed', 'adaptive') if any(s['policy'] == p for s in summary)]
    width = 0.36

    # 1. On-time %.
    fig, ax = plt.subplots(figsize=(6.0, 3.4), dpi=200)
    for k, p in enumerate(policies):
        xs = [i + (k - 0.5) * width for i in range(len(budgets))]
        ys = [next(s['on_time_pct'] for s in summary
                   if s['budget_min'] == b and s['policy'] == p) for b in budgets]
        bars = ax.bar(xs, ys, width - 0.04, color=COLORS[p], label=p)
        for bar, y in zip(bars, ys):
            ax.text(bar.get_x() + bar.get_width() / 2, y + 1.5, f'{y:.0f}%',
                    ha='center', va='bottom', fontsize=8, color=INK)
    ax.set_xticks(range(len(budgets)), [f'{b:g} min' for b in budgets])
    ax.set_ylim(0, 110)
    ax.set_ylabel('Tours finished on time (%)', color=INK_2, fontsize=9)
    ax.set_title('Tours finished on time, by budget', loc='left', fontsize=11, color=INK)
    _style(ax)
    ax.legend(frameon=False, fontsize=9, loc='upper left', ncol=2)
    fig.tight_layout()
    fig.savefig(results_dir / 'fig_on_time.png')
    plt.close(fig)

    # 2. Value delivered.
    fig, ax = plt.subplots(figsize=(6.0, 3.4), dpi=200)
    for k, p in enumerate(policies):
        data = [[r['value'] for r in rows if r['budget_min'] == b and r['policy'] == p]
                for b in budgets]
        pos = [i + (k - 0.5) * width for i in range(len(budgets))]
        bp = ax.boxplot(data, positions=pos, widths=width - 0.08, patch_artist=True,
                        medianprops={'color': INK, 'linewidth': 1.2},
                        whiskerprops={'color': INK_2}, capprops={'color': INK_2},
                        flierprops={'markerfacecolor': COLORS[p], 'markeredgecolor': 'white',
                                    'markersize': 5})
        for box in bp['boxes']:
            box.set_facecolor(COLORS[p])
            box.set_edgecolor('white')
        ax.plot([], [], color=COLORS[p], linewidth=6, label=p)
    ax.set_xticks(range(len(budgets)), [f'{b:g} min' for b in budgets])
    ax.set_ylabel('Tour value delivered (points)', color=INK_2, fontsize=9)
    ax.set_title('Tour value delivered before the deadline', loc='left', fontsize=11,
                 color=INK)
    _style(ax)
    ax.legend(frameon=False, fontsize=9, loc='upper left', ncol=2)
    fig.tight_layout()
    fig.savefig(results_dir / 'fig_value.png')
    plt.close(fig)

    # 3. Timeline of one seed: prefer one where adaptive is on time and fixed is late.
    pick = _pick_timeline_seed(rows, timeline_budget)
    if pick is not None:
        fig, ax = plt.subplots(figsize=(7.0, 2.6), dpi=200)
        deadline = timeline_budget * 60.0
        for row_i, p in enumerate(('adaptive', 'fixed')):
            path = results_dir / 'events' / f'{p}_{timeline_budget:g}min_seed{pick}.json'
            detail = json.loads(path.read_text(encoding='utf-8'))
            y = 1 - row_i
            for kind, t0, t1, stop in detail['intervals']:
                color = TIMELINE_COLORS.get(kind, ('#999999', kind))[0]
                ax.barh(y, (t1 - t0) / 60.0, left=t0 / 60.0, height=0.5, color=color,
                        edgecolor='white', linewidth=0.6)
                if kind.startswith('talk') and t1 - t0 > 40:
                    ax.text((t0 + t1) / 120.0, y, stop, ha='center', va='center',
                            fontsize=6.5, color='white')
            finish = next((e['t'] for e in detail['events'] if e['event'] == 'finish'), None)
            if finish is not None:
                ax.text(finish / 60.0 + 0.3, y, f'{finish / 60:.1f} min', va='center',
                        fontsize=8, color=INK)
        ax.axvline(deadline / 60.0, color=INK, linestyle='--', linewidth=1)
        ax.text(deadline / 60.0 + 0.3, 1.6, 'deadline', ha='left', fontsize=8, color=INK)
        ax.set_yticks([1, 0], ['adaptive', 'fixed'])
        ax.set_xlabel('Tour clock (min)', color=INK_2, fontsize=9)
        ax.set_ylim(-0.5, 1.8)
        ax.set_title(f'One {timeline_budget:g}-minute tour, same disruptions (seed {pick})',
                     loc='left', fontsize=11, color=INK)
        _style(ax)
        ax.yaxis.grid(False)
        handles = [plt.Rectangle((0, 0), 1, 1, color=c) for c, _ in TIMELINE_COLORS.values()]
        ax.legend(handles, [lbl for _, lbl in TIMELINE_COLORS.values()], frameon=False,
                  fontsize=7, ncol=5, loc='upper center', bbox_to_anchor=(0.5, -0.32))
        fig.tight_layout()
        fig.savefig(results_dir / 'fig_timeline.png')
        plt.close(fig)

    # 4. Planning time.
    times = []
    for path in sorted((results_dir / 'events').glob('adaptive_*.json')):
        detail = json.loads(path.read_text(encoding='utf-8'))
        times += [e['planning_ms'] for e in detail['events'] if 'planning_ms' in e]
    if times:
        fig, ax = plt.subplots(figsize=(6.0, 3.0), dpi=200)
        ax.hist(times, bins=40, color=COLORS['adaptive'], edgecolor='white', linewidth=0.5)
        ax.set_xlabel('Scheduler call (ms)', color=INK_2, fontsize=9)
        ax.set_ylabel('Calls', color=INK_2, fontsize=9)
        ax.set_title('Planning time per scheduler call', loc='left', fontsize=11, color=INK)
        note = f'{len(times)} calls, max {max(times):.0f} ms\n(target: under 1000 ms)'
        ax.text(0.99, 0.95, note,
                transform=ax.transAxes, ha='right', va='top', fontsize=8, color=INK_2)
        _style(ax)
        fig.tight_layout()
        fig.savefig(results_dir / 'fig_planning.png')
        plt.close(fig)
    return pick


def _pick_timeline_seed(rows, budget):
    """Return a seed where adaptive is on time and fixed is late (with a blockage, if any)."""
    fixed = {r['seed']: r for r in rows if r['budget_min'] == budget and r['policy'] == 'fixed'}
    adapt = {r['seed']: r for r in rows if r['budget_min'] == budget and r['policy'] == 'adaptive'}
    seeds = sorted(set(fixed) & set(adapt))
    good = [s for s in seeds if adapt[s]['on_time'] and not fixed[s]['on_time']]
    with_block = [s for s in good if adapt[s]['blocks_met'] > 0]
    for group in (with_block, good, seeds):
        if group:
            return group[0]
    return None


def main(argv=None):
    """Compute the statistics and draw the figures."""
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[1])
    parser.add_argument('--results', default=str(PACKAGE_DIR / 'results'))
    parser.add_argument('--timeline-budget', type=float, default=30.0)
    parser.add_argument('--no-figures', action='store_true')
    args = parser.parse_args(argv)
    results_dir = Path(args.results)
    rows = load_rows(results_dir / 'runs.csv')
    summary, tests = summarize(rows)
    with open(results_dir / 'summary.csv', 'w', newline='', encoding='utf-8') as f:
        writer = csv.DictWriter(f, fieldnames=list(summary[0]))
        writer.writeheader()
        writer.writerows(summary)
    write_markdown(results_dir / 'summary.md', summary, tests, len(rows))
    print((results_dir / 'summary.md').read_text(encoding='utf-8'))
    if not args.no_figures:
        pick = make_figures(rows, summary, results_dir, args.timeline_budget)
        print(f'figures written to {results_dir} (timeline seed {pick})')
    return 0


if __name__ == '__main__':
    sys.exit(main())
