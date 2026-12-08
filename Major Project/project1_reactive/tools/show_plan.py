#!/usr/bin/env python3
"""
Print the scheduler's tour for a building file (A3, milestone M2).

    python3 tools/show_plan.py                       # 15, 30 and 45 minutes
    python3 tools/show_plan.py --minutes 30
    python3 tools/show_plan.py --minutes 30 --blocked H_X --visited S1 S7 --at 6.0 3.0 --elapsed 10
    python3 tools/show_plan.py --extra-stops         # add two stops: the 12-stop timing

Each line shows a stop, the talk version, the planned arrival on the tour
clock and the leg's travel time. The footer shows predicted value, finish
time, feasibility and planning time. Times are tour time (D5).
"""

import argparse
import copy
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from project1_reactive.tour.building import Building  # noqa: E402
from project1_reactive.tour.scheduler import Scheduler  # noqa: E402
from project1_reactive.tour.tour_types import TourState  # noqa: E402

DEFAULT_BUILDING = Path(__file__).resolve().parent.parent / 'config' / 'building.yaml'
EXTRA_STOPS = [
    {'id': 'S11', 'name': 'Extra west', 'x': 0.85, 'y': 2.4, 'yaw': 3.1416,
     'segment': 'H_W', 'value': 4, 'required': False, 'core_talk_s': 60, 'full_talk_s': 120},
    {'id': 'S12', 'name': 'Extra north', 'x': 6.0, 'y': 7.15, 'yaw': 1.5708,
     'segment': 'H_N2', 'value': 5, 'required': False, 'core_talk_s': 75, 'full_talk_s': 150},
]


def clock(seconds):
    """Format tour seconds as m:ss."""
    if seconds == float('inf'):
        return '  inf'
    return f'{int(seconds // 60):2d}:{int(seconds % 60):02d}'


def print_plan(building, sched, state, title):
    """Plan from ``state`` and print it as a table."""
    sched.plan(state)                                   # warm the cache for a fair timing
    plan = sched.plan(state)
    print(f'\n{title}')
    print(f'  {"stop":5s} {"name":22s} {"talk":5s} {"arrive":>7s} {"leg":>6s} {"value":>6s}')
    for item in plan.items:
        if item.stop_id == 'END':
            print(f'  {"END":5s} {"back at the entrance":22s} {"":5s} {clock(item.eta_s):>7s} '
                  f'{clock(item.travel_s):>6s}')
            continue
        stop = building.stops[item.stop_id]
        tag = '*' if stop.required else ' '
        print(f'  {item.stop_id:5s} {stop.name[:21] + tag:22s} {item.talk:5s} '
              f'{clock(item.eta_s):>7s} {clock(item.travel_s):>6s} '
              f'{stop.talk_value(item.talk, sched.full_bonus):6.1f}')
    print(f'  value {plan.predicted_value:.1f}, finish {clock(plan.predicted_finish_s)} '
          f'of {clock(state.budget_s)}, feasible {plan.feasible}, '
          f'{len(plan.stop_ids())} stops, planning {plan.planning_ms:.0f} ms   (* = required)')
    return plan


def main(argv=None):
    """Command-line entry point."""
    parser = argparse.ArgumentParser(description="Print the scheduler's tour.")
    parser.add_argument('--building', default=str(DEFAULT_BUILDING))
    parser.add_argument('--minutes', type=float, nargs='+', default=None,
                        help='tour budgets (default: budgets_min in the building file)')
    parser.add_argument('--elapsed', type=float, default=0.0, help='minutes already used')
    parser.add_argument('--at', type=float, nargs=2, metavar=('X', 'Y'),
                        help='robot position (default: the entrance)')
    parser.add_argument('--visited', nargs='*', default=[], help='stops already visited')
    parser.add_argument('--blocked', nargs='*', default=[], help='blocked hall segments')
    parser.add_argument('--extra-stops', action='store_true',
                        help='add two stops (12 in total) for the A3 timing check')
    args = parser.parse_args(argv)

    data = Building.load(args.building).data
    if args.extra_stops:
        data = copy.deepcopy(data)
        data['stops'] = data['stops'] + copy.deepcopy(EXTRA_STOPS)
    building = Building(data)
    sched = Scheduler(building)
    x, y = args.at if args.at else building.entrance_xy
    for minutes in args.minutes or building.budgets_min:
        state = TourState(x=x, y=y, t_now=args.elapsed * 60.0, budget_s=minutes * 60.0,
                          visited=set(args.visited), blocked=set(args.blocked))
        title = (f'{minutes:g}-minute tour, {len(building.stops)} stops'
                 + (f', {args.elapsed:g} min elapsed' if args.elapsed else '')
                 + (f', visited {" ".join(args.visited)}' if args.visited else '')
                 + (f', blocked {" ".join(args.blocked)}' if args.blocked else ''))
        print_plan(building, sched, state, title)
    return 0


if __name__ == '__main__':
    sys.exit(main())
