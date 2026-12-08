#!/usr/bin/env python3
"""
Benchmark A* and the travel-time model on a building file (A2, step 4).

    python3 tools/benchmark_astar.py                  # config/building.yaml
    python3 tools/benchmark_astar.py --building config/building_lab.yaml

Prints the time for one plan_path() call between every pair of stops, the
robot's travel-time row, rebuilding the grid after a block, and the whole
travel-time matrix after a block. Targets (A2): one A* call under about
100 ms (else coarsen the grid to 0.2 m); every replan under 1 s.
Record the numbers in docs/A2_planning_benchmark.md.
"""

import argparse
from pathlib import Path
import statistics
import sys
import time

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from project1_reactive.tour.astar import plan_path, TravelModel  # noqa: E402
from project1_reactive.tour.building import Building  # noqa: E402

DEFAULT_BUILDING = Path(__file__).resolve().parent.parent / 'config' / 'building.yaml'


def ms_since(t0):
    """Return milliseconds since ``t0``."""
    return (time.perf_counter() - t0) * 1000.0


def main(argv=None):
    """Command-line entry point."""
    parser = argparse.ArgumentParser(description='Benchmark A* and travel times.')
    parser.add_argument('--building', default=str(DEFAULT_BUILDING))
    args = parser.parse_args(argv)

    building = Building.load(args.building)
    print(f'{args.building}: grid {building.width} x {building.height} cells '
          f'at {building.resolution} m, {len(building.stops)} stops, '
          f'{len(building.segments)} hall segments')
    building.grid()                                    # cached after the first call

    points = [(s.x, s.y) for s in building.stop_list()] + [building.entrance_xy]
    times = []
    for a in points:
        for b in points:
            if a != b:
                t0 = time.perf_counter()
                plan_path(building, a, b)
                times.append(ms_since(t0))
    print(f'plan_path (one A* call): {len(times)} calls, mean {statistics.mean(times):.1f} ms, '
          f'max {max(times):.1f} ms   (target < 100 ms)')

    travel = TravelModel(building)
    x, y = building.entrance_xy
    t0 = time.perf_counter()
    travel.set_position(x, y)
    print(f'robot travel-time row (one Dijkstra): {ms_since(t0):.1f} ms')

    worst = 0.0
    for seg in building.segments:
        t0 = time.perf_counter()
        building.grid({seg})
        for stop_id in list(building.stops) + [TravelModel.END]:
            travel.length(stop_id, TravelModel.END, {seg})
        worst = max(worst, ms_since(t0))
    print(f'grid + full travel-time matrix after one block: worst {worst:.1f} ms '
          f'(target < 1000 ms)')
    return 0


if __name__ == '__main__':
    sys.exit(main())
