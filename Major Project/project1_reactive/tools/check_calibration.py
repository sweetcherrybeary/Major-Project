#!/usr/bin/env python3
"""
Compare predicted and actual times of a Gazebo tour (B5 step 1).

Run a tour WITHOUT disruptions first (use_injector:=false), then:

    python3 tools/check_calibration.py                     # newest log in ~/tour_logs
    python3 tools/check_calibration.py ~/tour_logs/adaptive_30min_seed101_....json

It prints every leg (planned travel time vs actual, both in tour seconds),
the predicted vs actual finish, and a straight-line fit

    actual leg time = a x planned leg time + b

over the legs that finished without a replan. ``a`` > 1 means the robot is
slower than the planning speed: divide ``robot_speed_mps`` by ``a``. ``b`` is
the fixed extra time per leg (turning to the stop's heading, slowing down,
settling): use it for ``turn_overhead_s``. Both live in config/building.yaml
and change the headless simulator too, which is the point: the plan says to
adjust speed and turning overhead together until predicted and actual finish
agree within about 10 %.
"""

import argparse
import json
from pathlib import Path
import sys

import yaml

DEFAULT_LOGS = Path('~/tour_logs').expanduser()
DEFAULT_BUILDING = Path(__file__).resolve().parent.parent / 'config' / 'building.yaml'


def completed_legs(events):
    """
    Return (stop, planned_s, actual_s) for every leg that ended in an arrival.

    The tour manager logs ``go`` (with the planned ``estimate_s``) whenever it
    sends a leg, including after a replan, and ``arrived`` (with ``actual_s``
    measured from that leg's start). So each arrival pairs with the latest
    ``go`` to the same stop; a leg cut short by a replan never gets an arrival.
    """
    legs = []
    current = None
    for event in events:
        kind = event.get('event')
        if kind == 'go':
            current = event
        elif kind == 'arrived':
            if (current is not None and current.get('stop') == event.get('stop')
                    and 'actual_s' in event and 'estimate_s' in current):
                legs.append((event['stop'], float(current['estimate_s']),
                             float(event['actual_s'])))
            current = None
    return legs


def fit_line(legs):
    """Least-squares fit actual = a x planned + b; returns (a, b)."""
    n = len(legs)
    if n == 0:
        return float('nan'), float('nan')
    xs = [p for _, p, _ in legs]
    ys = [a for _, _, a in legs]
    mx, my = sum(xs) / n, sum(ys) / n
    sxx = sum((x - mx) ** 2 for x in xs)
    if n < 2 or sxx < 1e-9:
        return my / mx if mx > 0 else float('nan'), 0.0
    a = sum((x - mx) * (y - my) for x, y in zip(xs, ys)) / sxx
    return a, my - a * mx


def start_prediction(events):
    """Return the predicted finish (tour s) of the first plan, or None."""
    for event in events:
        if event.get('event') == 'plan' and event.get('reason') == 'start':
            return event.get('predicted_finish_s')
    return None


def newest_log(folder):
    """Return the newest tour log JSON in ``folder``."""
    logs = sorted(Path(folder).expanduser().glob('*.json'), key=lambda p: p.stat().st_mtime)
    if not logs:
        raise SystemExit(f'no tour logs (*.json) in {folder}')
    return logs[-1]


def main(argv=None):
    """Command-line entry point."""
    parser = argparse.ArgumentParser(description='Check the speed and overhead calibration.')
    parser.add_argument('log', nargs='?', help='tour log JSON (default: newest in ~/tour_logs)')
    parser.add_argument('--building', default=str(DEFAULT_BUILDING))
    args = parser.parse_args(argv)

    path = Path(args.log).expanduser() if args.log else newest_log(DEFAULT_LOGS)
    data = json.loads(path.read_text(encoding='utf-8'))
    events, row = data.get('events', []), data.get('row', {})
    with open(args.building, encoding='utf-8') as handle:
        building = yaml.safe_load(handle)
    speed = float(building.get('robot_speed_mps', 0.2))
    overhead = float(building.get('turn_overhead_s', 0.0))

    print(f'{path.name}: policy {row.get("policy")}, budget {row.get("budget_min")} min, '
          f'blocks met {row.get("blocks_met")}')
    if row.get('blocks_met'):
        print('  note: this run met a blockage; calibrate on a run without disruptions')

    legs = completed_legs(events)
    print(f'\n  {"stop":5s} {"planned":>8s} {"actual":>8s} {"ratio":>6s}   (tour seconds)')
    for stop, planned, actual in legs:
        ratio = actual / planned if planned > 0 else float('nan')
        print(f'  {stop:5s} {planned:8.1f} {actual:8.1f} {ratio:6.2f}')

    predicted = start_prediction(events)
    finish = row.get('finish_s')
    if predicted and finish:
        error = 100.0 * (finish - predicted) / predicted
        verdict = 'OK (within 10 %)' if abs(error) <= 10.0 else 'adjust (more than 10 %)'
        print(f'\n  predicted finish {predicted:.0f} s, actual {finish:.0f} s: '
              f'{error:+.1f} %  -> {verdict}')

    if len(legs) >= 2:
        a, b = fit_line(legs)
        planned_total = sum(p for _, p, _ in legs)
        actual_total = sum(x for _, _, x in legs)
        print(f'\n  {len(legs)} legs: actual = {a:.2f} x planned {b:+.1f} s '
              f'(totals: planned {planned_total:.0f} s, actual {actual_total:.0f} s)')
        print('  suggestion for config/building.yaml (then rebuild and rerun):')
        print(f'    robot_speed_mps: {speed / a:.3f}     # now {speed:g}')
        print(f'    turn_overhead_s: {max(b, 0.0):.0f}         # now {overhead:g}')
        print('  Change both together, rerun the undisturbed tour, and stop when the finish')
        print('  error is within about 10 %. Rerun the headless experiments afterwards.')
    else:
        print('\n  fewer than 2 completed legs: run a longer tour without disruptions')
    return 0


if __name__ == '__main__':
    sys.exit(main())
