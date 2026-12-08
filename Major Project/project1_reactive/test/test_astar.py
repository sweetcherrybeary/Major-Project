"""Extra A* checks for work package A2 (the rest are in test_tour_planning.py)."""

import math
from pathlib import Path
import random
import time

import numpy as np
from project1_reactive.tour.astar import (astar_cells, cells_on_line, line_of_sight,
                                          plan_path, shortest_tree, SQRT2)
from project1_reactive.tour.building import Building
import pytest

BUILDING_FILE = Path(__file__).resolve().parent.parent / 'config' / 'building.yaml'


@pytest.fixture(scope='module')
def building():
    """Load the real building file once."""
    return Building.load(BUILDING_FILE)


def cell_path_cost(cells):
    """Return the grid cost of a cell path (1 per straight step, sqrt 2 per diagonal)."""
    cost = 0.0
    for (r0, c0), (r1, c1) in zip(cells, cells[1:]):
        cost += SQRT2 if (r0 != r1 and c0 != c1) else 1.0
    return cost


@pytest.mark.parametrize('blocked', [(), ('H_X',), ('H_S1', 'H_N2')])
def test_astar_matches_dijkstra_on_random_queries(building, blocked):
    """A* finds the same shortest grid distance as Dijkstra on 50 random queries."""
    grid = building.grid(blocked)
    free = list(zip(*(~grid).nonzero()))
    rng = random.Random(4023)
    for _ in range(50):
        start = tuple(int(v) for v in rng.choice(free))
        goal = tuple(int(v) for v in rng.choice(free))
        dist, _ = shortest_tree(grid, start)
        cells = astar_cells(grid, start, goal)
        if goal not in dist:
            assert cells is None
            continue
        assert cells is not None
        assert cells[0] == start and cells[-1] == goal
        assert cell_path_cost(cells) == pytest.approx(dist[goal], abs=1e-9)


def wall_distance(building, x, y):
    """Return the distance from (x, y) to the nearest wall rectangle."""
    return min(math.hypot(max(x0 - x, 0.0, x - x1), max(y0 - y, 0.0, y - y1))
               for x0, y0, x1, y1 in building.walls)


def test_paths_keep_the_inflation_clearance(building):
    """Every point on every path, not just the waypoints, keeps the inflation distance."""
    points = [(s.x, s.y) for s in building.stop_list()]
    closest = math.inf
    for a in points:
        for b in points:
            if a == b:
                continue
            path, _ = plan_path(building, a, b)
            for (x0, y0), (x1, y1) in zip(path, path[1:]):
                n = max(1, int(math.hypot(x1 - x0, y1 - y0) / 0.01))
                for k in range(n + 1):
                    t = k / n
                    closest = min(closest, wall_distance(building, x0 + (x1 - x0) * t,
                                                         y0 + (y1 - y0) * t))
    assert closest >= building.inflation - 1e-6, f'closest {closest:.3f} m'


def test_line_of_sight_sees_grazed_cells():
    """A line through a cell corner checks both cells beside the corner."""
    grid = np.zeros((3, 3), dtype=bool)
    grid[0, 1] = True                       # only touched at the corner by (0,0)-(2,2)
    assert not line_of_sight(grid, (0, 0), (2, 2))
    assert line_of_sight(grid, (0, 0), (2, 0))
    assert list(cells_on_line((0, 0), (0, 3))) == [(0, 0), (0, 1), (0, 2), (0, 3)]


def test_path_length_close_to_grid_distance(building):
    """The shortcut path is never longer than the raw grid path (plus rounding)."""
    grid = building.grid()
    for stop in building.stop_list():
        start = building.to_cell(*building.entrance_xy)
        goal = building.to_cell(stop.x, stop.y)
        cells = astar_cells(grid, start, goal)
        _, length = plan_path(building, building.entrance_xy, (stop.x, stop.y))
        grid_length = cell_path_cost(cells) * building.resolution
        assert length <= grid_length + 2 * building.resolution


def test_one_plan_path_call_is_fast(building):
    """A2 step 4: one A* call well under 100 ms (measured: about 2 ms mean)."""
    building.grid()                                   # build the cached grid first
    worst = 0.0
    for stop in building.stop_list():
        t0 = time.perf_counter()
        plan_path(building, building.entrance_xy, (stop.x, stop.y))
        worst = max(worst, time.perf_counter() - t0)
    assert worst < 0.1, f'slowest call {worst * 1000:.1f} ms'
    assert math.isfinite(worst)
