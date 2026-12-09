#!/usr/bin/env python3
"""
Choose a seed for the Gazebo demo runs (B5 step 2).

The demo shows the fixed and the adaptive policy on the SAME seed with a
blocked hall. A good seed has at least one blockage that both policies run
into, and the headless simulator shows the policies ending differently.

    python3 tools/pick_demo_seed.py                   # 30-minute budget, seeds 101-130
    python3 tools/pick_demo_seed.py --budget 15 --seeds 101-160

Columns: blocks (segment@tour-second) in the seed, then for each policy:
blocks met, on time, finish (tour min), value. Seeds are ranked: both
policies meet a block, then adaptive on time while fixed is late, then a
single blockage (one blocked hall, as the plan asks; easier to explain),
then the value difference. Gazebo injects only the blockages by default (no crowds
or small delays), so expect the Gazebo runs to be a bit faster than these.
"""

import argparse
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from project1_reactive.tour.building import Building  # noqa: E402
from project1_reactive.tour.scheduler import Scheduler  # noqa: E402
from project1_reactive.tour.sim import make_disruptions, run_one  # noqa: E402

DEFAULT_BUILDING = Path(__file__).resolve().parent.parent / 'config' / 'building.yaml'


def parse_seeds(text):
    """Turn '101-130' or '1,5,9' into a list of ints."""
    seeds = []
    for part in text.split(','):
        if '-' in part:
            lo, hi = part.split('-')
            seeds.extend(range(int(lo), int(hi) + 1))
        else:
            seeds.append(int(part))
    return seeds


def main(argv=None):
    """Command-line entry point."""
    parser = argparse.ArgumentParser(description='Choose a seed for the Gazebo demo.')
    parser.add_argument('--budget', type=float, default=30.0, help='tour minutes')
    parser.add_argument('--seeds', default='101-130')
    parser.add_argument('--intensity', default='medium')
    parser.add_argument('--top', type=int, default=8)
    parser.add_argument('--building', default=str(DEFAULT_BUILDING))
    args = parser.parse_args(argv)

    building = Building.load(args.building)
    scheduler = Scheduler(building)
    rows = []
    for seed in parse_seeds(args.seeds):
        dis = make_disruptions(seed, building, args.budget * 60.0, args.intensity)
        if not dis.blocks:
            continue
        fixed = run_one(building, 'fixed', args.budget, seed, args.intensity, scheduler)
        adaptive = run_one(building, 'adaptive', args.budget, seed, args.intensity, scheduler)
        both_meet = fixed.blocks_met > 0 and adaptive.blocks_met > 0
        contrast = adaptive.on_time and not fixed.on_time
        single = len(dis.blocks) == 1
        rows.append(((both_meet, contrast, single, adaptive.value - fixed.value), seed, dis,
                     fixed, adaptive))
    rows.sort(key=lambda r: r[0], reverse=True)

    print(f'{args.budget:g}-minute tours, {args.intensity} disruptions, seeds {args.seeds}')
    print(f'  {"seed":>4s}  {"blocks":22s} | {"fixed: met on-time finish value":32s} | '
          f'adaptive: met on-time finish value')
    for _, seed, dis, fixed, adaptive in rows[:args.top]:
        blocks = ' '.join(f'{seg}@{t:.0f}' for seg, t in dis.blocks)
        cells = []
        for r in (fixed, adaptive):
            cells.append(f'{r.blocks_met:3d} {str(r.on_time):>7s} {r.finish_s / 60.0:6.1f} '
                         f'{r.value:6.1f}')
        print(f'  {seed:4d}  {blocks:22s} | {cells[0]:32s} | {cells[1]}')
    if rows:
        best = rows[0][1]
        print(f'\nSuggested demo seed: {best}')
        print(f'  ros2 launch project1_reactive tour_sim.launch.py policy:=fixed '
              f'budget_min:={args.budget:g} seed:={best}')
        print(f'  ros2 launch project1_reactive tour_sim.launch.py policy:=adaptive '
              f'budget_min:={args.budget:g} seed:={best}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
