#!/usr/bin/env python3
"""
Measure how far the scheduler is from the true optimum (work package A3, report).

Builds random small instances from the real building (7-8 stops including
the entrance, as the plan asks; change with --sizes; a random budget), finds
the best value by brute force over every subset and order, and compares it
with the scheduler's plan. Core talks only, no reserve, so both solve
exactly the same problem.

Usage (from the package folder):

    python3 tools/optimality_gap.py --instances 50
    python3 tools/optimality_gap.py --sizes 6 7      # faster, smaller instances

Record the printed line in docs/A3_scheduler_results.md.
"""

import argparse
import itertools
from pathlib import Path
import random
import statistics
import sys

PACKAGE_DIR = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PACKAGE_DIR))

from project1_reactive.tour.building import Building  # noqa: E402
from project1_reactive.tour.scheduler import Scheduler  # noqa: E402
from project1_reactive.tour.tour_types import TourState  # noqa: E402


def brute_force(sched, state, ids):
    """Return the best value over all subsets (with every required stop) and orders."""
    stops = sched.building.stops
    required = [s for s in ids if stops[s].required]
    optional = [s for s in ids if not stops[s].required]
    best = 0.0
    for r in range(len(optional) + 1):
        for subset in itertools.combinations(optional, r):
            chosen = required + list(subset)
            value = sum(stops[s].value for s in chosen)
            if value <= best:
                continue
            fits = any(sched.plan_time(list(order), {}, state) <= state.budget_s
                       for order in itertools.permutations(chosen))
            if fits:
                best = value
    return best


def main(argv=None):
    """Run the comparison and print the average and worst gap."""
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[1])
    parser.add_argument('--building', default=str(PACKAGE_DIR / 'config' / 'building.yaml'))
    parser.add_argument('--instances', type=int, default=50)
    parser.add_argument('--seed', type=int, default=0)
    parser.add_argument('--sizes', type=int, nargs='+', default=[7, 8],
                        help='stops per instance, entrance included (default 7 8)')
    args = parser.parse_args(argv)
    full = Building.load(args.building)
    rng = random.Random(args.seed)
    others = [s for s in full.stops if s != full.entrance_id]
    gaps = []
    for _ in range(args.instances):
        keep = {full.entrance_id, *rng.sample(others, rng.choice(args.sizes) - 1)}
        data = dict(full.data)
        data['stops'] = [s for s in full.data['stops'] if s['id'] in keep]
        b = Building(data)
        sched = Scheduler(b, allow_full=False)
        x, y = b.entrance_xy
        state = TourState(x=x, y=y, budget_s=rng.uniform(8.0, 18.0) * 60.0)
        plan = sched.plan(state, reserve_s=0.0)
        best = brute_force(sched, state, sorted(keep))
        if best > 0:
            gaps.append(100.0 * (best - plan.predicted_value) / best)
    exact = sum(g < 1e-9 for g in gaps)
    print(f'{len(gaps)} instances of {"/".join(map(str, args.sizes))} stops, seed {args.seed}: '
          f'mean gap {statistics.mean(gaps):.2f}%, '
          f'worst {max(gaps):.1f}%, optimal in {exact} ({100.0 * exact / len(gaps):.0f}%)')
    return 0


if __name__ == '__main__':
    sys.exit(main())
