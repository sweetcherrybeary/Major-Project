#!/usr/bin/env python3
"""
Calibrate a building file (work packages A1 and A7).

Prints the numbers that decide whether the three budgets are three different
regimes, and checks the detour rule:

* shortest tour through every stop, and its driving time;
* required stops only, core talks;
* every stop with core talks, and with full talks;
* for each hall segment: blocked alone, is every stop still reachable?

Targets for the Gazebo building (plan, A1): required-only core <= 60% of the
smallest budget, all-core about 25 min, all-full about 40 min.

Usage (from the package folder):

    python3 tools/calibrate.py                          # config/building.yaml
    python3 tools/calibrate.py config/building_lab.yaml
"""

import argparse
import itertools
import math
from pathlib import Path
import sys

PACKAGE_DIR = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PACKAGE_DIR))

from project1_reactive.tour.astar import TravelModel  # noqa: E402
from project1_reactive.tour.building import Building  # noqa: E402


def shortest_tour(travel, ids, blocked=()):
    """Return the length of the shortest closed tour END -> ids -> END (Held-Karp)."""
    rest = [s for s in ids if s != 'END']
    if not rest:
        return 0.0
    n = len(rest)
    best = {}
    for k, s in enumerate(rest):
        best[(1 << k, k)] = travel.length('END', s, blocked)
    for size in range(2, n + 1):
        for combo in itertools.combinations(range(n), size):
            mask = sum(1 << c for c in combo)
            for last in combo:
                prev = mask & ~(1 << last)
                best[(mask, last)] = min(
                    best[(prev, p)] + travel.length(rest[p], rest[last], blocked)
                    for p in combo if p != last)
    full = (1 << n) - 1
    return min(best[(full, k)] + travel.length(rest[k], 'END', blocked) for k in range(n))


def main(argv=None):
    """Print the calibration numbers and the detour check."""
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[1])
    parser.add_argument('building', nargs='?', default=str(PACKAGE_DIR / 'config' /
                                                           'building.yaml'))
    args = parser.parse_args(argv)
    b = Building.load(args.building)
    travel = TravelModel(b)
    stops = b.stops
    ids = list(stops)
    spm = b.seconds_per_meter
    over = b.turn_overhead_s
    required = [s for s in ids if stops[s].required]

    all_len = shortest_tour(travel, ids)
    req_len = shortest_tour(travel, required)
    core = sum(s.core_talk_s for s in stops.values())
    full = sum(s.full_talk_s for s in stops.values())
    req_core = sum(stops[s].core_talk_s for s in required)
    budgets = b.budgets_min
    print(f'{b.name}: {len(ids)} stops, {len(required)} required, '
          f'{spm:.1f} tour-s per meter (time scale {b.time_scale:g}, '
          f'{b.robot_speed:g} m/s)')
    print(f'  shortest all-stops tour  {all_len:6.1f} m = {all_len * spm / 60:5.1f} tour-min '
          f'of driving ({all_len / b.robot_speed / 60:.1f} wall min)')
    t_req = req_len * spm + req_core + over * len(required)
    t_core = all_len * spm + core + over * len(ids)
    t_full = all_len * spm + full + over * len(ids)
    print(f'  required only, core      {t_req / 60:5.1f} min  (target <= '
          f'{0.6 * min(budgets):.1f}, 60% of {min(budgets):g})')
    print(f'  all stops, core talks    {t_core / 60:5.1f} min')
    print(f'  all stops, full talks    {t_full / 60:5.1f} min')
    print(f'  budgets {budgets} tour-min = '
          f'{[round(m / b.time_scale, 1) for m in budgets]} wall min')
    ok = True
    print('  detour check (one segment blocked):')
    for seg in sorted(b.segments):
        reach = all(math.isfinite(travel.length(a, c, {seg}))
                    for a, c in itertools.combinations(ids + ['END'], 2))
        ok = ok and reach
        extra = shortest_tour(travel, ids, {seg}) - all_len if reach else math.nan
        print(f'    {seg:6s} every stop reachable: {reach}   all-stops tour {extra:+.1f} m')
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
