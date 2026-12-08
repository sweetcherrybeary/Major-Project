#!/usr/bin/env python3
"""
Run the headless tour experiments (work package A6).

Every combination of budget x policy x seed is simulated with the same
seeded disruptions for both policies (paired design). Results go to:

    results/runs.csv               one row per tour
    results/disruptions/*.json     the disruptions of every seed and budget
    results/events/*.json          event log and timeline of every tour

Usage (from the package folder):

    python3 tools/run_experiments.py                    # test seeds 101-130
    python3 tools/run_experiments.py --seeds 1-10       # tuning seeds only
    python3 tools/run_experiments.py --budgets 15 30 45 --policies fixed adaptive

Tune on seeds 1-10 only. Freeze the parameters before running 101-130 (D4 of
the experiment protocol), and never change them after seeing those results.
"""

import argparse
import csv
import json
from multiprocessing import Pool
from pathlib import Path
import sys
import time

PACKAGE_DIR = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PACKAGE_DIR))

from project1_reactive.tour.building import Building  # noqa: E402
from project1_reactive.tour.sim import make_disruptions, TourSimulator  # noqa: E402

_SIM = None


def parse_seeds(text):
    """Parse '101-130' or '1,2,5' into a list of ints."""
    seeds = []
    for part in text.split(','):
        if '-' in part:
            lo, hi = part.split('-')
            seeds.extend(range(int(lo), int(hi) + 1))
        else:
            seeds.append(int(part))
    return seeds


def _init(building_path):
    """Load the building once per worker process."""
    global _SIM
    _SIM = TourSimulator(Building.load(building_path))


def _run(job):
    """Simulate one tour in a worker; return (summary row, detail dict)."""
    policy, budget, seed, intensity = job
    result = _SIM.run(policy, budget, seed, intensity=intensity)
    detail = {'policy': policy, 'budget_min': budget, 'seed': seed,
              'events': result.events, 'intervals': result.intervals}
    return result.row(), detail


def main(argv=None):
    """Run the experiment grid and write the results."""
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[1])
    parser.add_argument('--building', default=str(PACKAGE_DIR / 'config' / 'building.yaml'))
    parser.add_argument('--seeds', default='101-130')
    parser.add_argument('--budgets', nargs='+', type=float, default=[15, 30, 45])
    parser.add_argument('--policies', nargs='+', default=['fixed', 'adaptive'])
    parser.add_argument('--intensity', default='medium', choices=['low', 'medium', 'high'])
    parser.add_argument('--out', default=str(PACKAGE_DIR / 'results'))
    parser.add_argument('--workers', type=int, default=0, help='0 = one per CPU')
    args = parser.parse_args(argv)

    out = Path(args.out)
    (out / 'events').mkdir(parents=True, exist_ok=True)
    (out / 'disruptions').mkdir(parents=True, exist_ok=True)
    seeds = parse_seeds(args.seeds)
    building = Building.load(args.building)
    for budget in args.budgets:
        for seed in seeds:
            d = make_disruptions(seed, building, budget * 60.0, args.intensity)
            name = f'seed{seed}_{budget:g}min_{args.intensity}.json'
            (out / 'disruptions' / name).write_text(d.to_json(), encoding='utf-8')

    jobs = [(p, b, s, args.intensity) for b in args.budgets for s in seeds for p in args.policies]
    t0 = time.perf_counter()
    workers = args.workers or None
    with Pool(workers, initializer=_init, initargs=(args.building,)) as pool:
        results = pool.map(_run, jobs, chunksize=4)

    rows = []
    for row, detail in results:
        row['intensity'] = args.intensity
        rows.append(row)
        name = f"{detail['policy']}_{detail['budget_min']:g}min_seed{detail['seed']}.json"
        (out / 'events' / name).write_text(json.dumps(detail), encoding='utf-8')
    csv_path = out / 'runs.csv'
    with open(csv_path, 'w', newline='', encoding='utf-8') as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    print(f'{len(rows)} tours in {time.perf_counter() - t0:.1f} s -> {csv_path}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
