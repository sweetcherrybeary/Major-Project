"""
Paths and travel times on the building grid (work package A2).

* ``plan_path``     -- A* (8-connected, octile heuristic, no corner cutting),
                       then a line-of-sight shortcut and resampling so
                       waypoints are at most ``max_step`` apart.
* ``shortest_tree`` -- Dijkstra from one source to every cell, with parents,
                       so one call gives the paths to all stops.
* ``TravelModel``   -- travel times between the robot, the stops and the end,
                       with per-segment slowdowns (crowds, learned leg times).

Lengths are meters; times are tour seconds.
"""

import heapq
import math

SQRT2 = math.sqrt(2.0)
_STEPS = ((-1, -1, SQRT2), (-1, 0, 1.0), (-1, 1, SQRT2), (0, -1, 1.0),
          (0, 1, 1.0), (1, -1, SQRT2), (1, 0, 1.0), (1, 1, SQRT2))


def _neighbors(grid, row, col):
    """Yield free (row, col, cost) neighbors; diagonals may not cut corners."""
    h, w = grid.shape
    for dr, dc, cost in _STEPS:
        r, c = row + dr, col + dc
        if not (0 <= r < h and 0 <= c < w) or grid[r, c]:
            continue
        if dr and dc and (grid[row + dr, col] or grid[row, col + dc]):
            continue
        yield r, c, cost


def nearest_free_cell(grid, cell, max_radius=6):
    """Return ``cell`` if free, else the closest free cell within ``max_radius`` cells."""
    row, col = cell
    if not grid[row, col]:
        return cell
    h, w = grid.shape
    best = None
    for radius in range(1, max_radius + 1):
        for r in range(row - radius, row + radius + 1):
            for c in range(col - radius, col + radius + 1):
                if 0 <= r < h and 0 <= c < w and not grid[r, c]:
                    d = (r - row) ** 2 + (c - col) ** 2
                    if best is None or d < best[0]:
                        best = (d, (r, c))
        if best is not None:
            return best[1]
    return None


def astar_cells(grid, start, goal):
    """Return the list of cells from start to goal, or None if unreachable."""
    if grid[start] or grid[goal]:
        return None

    def heuristic(cell):
        dr = abs(cell[0] - goal[0])
        dc = abs(cell[1] - goal[1])
        return (dr + dc) + (SQRT2 - 2.0) * min(dr, dc)

    g = {start: 0.0}
    parent = {start: None}
    counter = 0
    frontier = [(heuristic(start), counter, start)]
    closed = set()
    while frontier:
        _, _, cell = heapq.heappop(frontier)
        if cell in closed:
            continue
        if cell == goal:
            path = []
            while cell is not None:
                path.append(cell)
                cell = parent[cell]
            return path[::-1]
        closed.add(cell)
        for r, c, cost in _neighbors(grid, cell[0], cell[1]):
            new_g = g[cell] + cost
            nxt = (r, c)
            if new_g < g.get(nxt, math.inf):
                g[nxt] = new_g
                parent[nxt] = cell
                counter += 1
                heapq.heappush(frontier, (new_g + heuristic(nxt), counter, nxt))
    return None


def cells_on_line(a, b):
    """
    Yield every cell the straight line from cell center a to cell center b touches.

    A supercover grid walk: unlike sampling, it never skips a cell the line
    only grazes. Where the line passes exactly through a cell corner, both
    cells beside the corner are included, so the check stays conservative.
    """
    (r0, c0), (r1, c1) = a, b
    n_r, n_c = abs(r1 - r0), abs(c1 - c0)
    step_r = 1 if r1 > r0 else -1
    step_c = 1 if c1 > c0 else -1
    r, c = r0, c0
    yield r, c
    i_r = i_c = 0
    while i_r < n_r or i_c < n_c:
        decision = (1 + 2 * i_c) * n_r - (1 + 2 * i_r) * n_c
        if decision == 0:                      # exactly through a corner
            yield r, c + step_c
            yield r + step_r, c
            r += step_r
            c += step_c
            i_r += 1
            i_c += 1
        elif decision < 0:                     # next crossing is a column line
            c += step_c
            i_c += 1
        else:                                  # next crossing is a row line
            r += step_r
            i_r += 1
        yield r, c


def line_of_sight(grid, a, b):
    """Return True if the straight line between cells a and b crosses only free cells."""
    return not any(grid[r, c] for r, c in cells_on_line(a, b))


def shortcut(grid, cells):
    """Drop cells that a straight line can skip (greedy line-of-sight)."""
    if len(cells) <= 2:
        return list(cells)
    out = [cells[0]]
    i = 0
    while i < len(cells) - 1:
        j = len(cells) - 1
        while j > i + 1 and not line_of_sight(grid, cells[i], cells[j]):
            j -= 1
        out.append(cells[j])
        i = j
    return out


def resample(points, max_step=1.0):
    """Insert points so consecutive points are at most ``max_step`` meters apart."""
    out = [points[0]]
    for (x0, y0), (x1, y1) in zip(points, points[1:]):
        n = max(1, int(math.ceil(math.hypot(x1 - x0, y1 - y0) / max_step)))
        for k in range(1, n + 1):
            out.append((x0 + (x1 - x0) * k / n, y0 + (y1 - y0) * k / n))
    return out


def polyline_length(points):
    """Return the length of a polyline in meters."""
    return sum(math.hypot(x1 - x0, y1 - y0) for (x0, y0), (x1, y1) in zip(points, points[1:]))


def plan_path(building, start_xy, goal_xy, blocked=(), max_step=1.0):
    """
    Plan a path in world coordinates.

    Returns ``(waypoints, length_m)``; waypoints start at ``start_xy`` and end
    exactly at ``goal_xy``. Returns None if the goal cannot be reached.
    """
    grid = building.grid(blocked)
    start = nearest_free_cell(grid, building.to_cell(*start_xy))
    goal = nearest_free_cell(grid, building.to_cell(*goal_xy))
    if start is None or goal is None:
        return None
    cells = astar_cells(grid, start, goal)
    if cells is None:
        return None
    cells = shortcut(grid, cells)
    points = [tuple(start_xy)] + [building.to_world(c) for c in cells[1:-1]] + [tuple(goal_xy)]
    points = resample(points, max_step)
    return points, polyline_length(points)


def shortest_tree(grid, start):
    """Dijkstra from ``start`` over the grid: returns (dist, parent) dicts keyed by cell."""
    dist = {start: 0.0}
    parent = {start: None}
    frontier = [(0.0, start)]
    while frontier:
        d, cell = heapq.heappop(frontier)
        if d > dist[cell]:
            continue
        for r, c, cost in _neighbors(grid, cell[0], cell[1]):
            nd = d + cost
            if nd < dist.get((r, c), math.inf):
                dist[(r, c)] = nd
                parent[(r, c)] = cell
                heapq.heappush(frontier, (nd, (r, c)))
    return dist, parent


def segment_lengths(building, points, step=0.1):
    """Return {segment id or None: meters} for a polyline, sampled every ``step`` m."""
    out = {}
    for (x0, y0), (x1, y1) in zip(points, points[1:]):
        length = math.hypot(x1 - x0, y1 - y0)
        n = max(1, int(math.ceil(length / step)))
        for k in range(n):
            t = (k + 0.5) / n
            seg = building.segment_at(x0 + (x1 - x0) * t, y0 + (y1 - y0) * t)
            out[seg] = out.get(seg, 0.0) + length / n
    return out


class TravelModel:
    """
    Travel times between named points: the robot (``'POS'``), the stops and ``'END'``.

    One Dijkstra per source gives the lengths and the per-segment breakdown
    of the paths to every other point. Stop-to-stop results are cached per
    set of blocked segments; the robot's own row is recomputed when it moves.
    """

    END = 'END'
    POS = 'POS'

    def __init__(self, building):
        """Create the model for a building."""
        self.building = building
        self.points = {sid: (s.x, s.y) for sid, s in building.stops.items()}
        self.points[self.END] = building.entrance_xy
        self._rows = {}           # (blocked, source id) -> {target: (length, seg_lengths)}
        self._pos_key = None
        self._pos_row = None

    def _row(self, blocked, source_xy):
        """Return {target id: (length, seg_lengths) or None} for one source point."""
        grid = self.building.grid(blocked)
        start = nearest_free_cell(grid, self.building.to_cell(*source_xy))
        row = {}
        if start is None:
            return {t: None for t in self.points}
        dist, parent = shortest_tree(grid, start)
        res = self.building.resolution
        for target, xy in self.points.items():
            cell = nearest_free_cell(grid, self.building.to_cell(*xy))
            if cell is None or cell not in dist:
                row[target] = None
                continue
            cells = []
            c = cell
            while c is not None:
                cells.append(c)
                c = parent[c]
            cells.reverse()
            pts = [self.building.to_world(c) for c in cells]
            pts = [tuple(source_xy)] + pts[1:-1] + [xy] if len(pts) > 1 else [tuple(source_xy), xy]
            seglens = segment_lengths(self.building, pts, step=max(res, 0.2))
            row[target] = (dist[cell] * res, seglens)
        return row

    def set_position(self, x, y, blocked=()):
        """Recompute the robot's row if the robot moved or the blocked set changed."""
        key = (round(x, 2), round(y, 2), frozenset(blocked))
        if key != self._pos_key:
            self._pos_row = self._row(frozenset(blocked), (x, y))
            self._pos_key = key

    def _lookup(self, a, b, blocked):
        """Return (length, seg_lengths) or None for a leg between two named points."""
        if a == b:
            return (0.0, {})
        if a == self.POS:
            return self._pos_row[b]
        key = (frozenset(blocked), a)
        if key not in self._rows:
            self._rows[key] = self._row(frozenset(blocked), self.points[a])
        return self._rows[key][b]

    def length(self, a, b, blocked=()):
        """Return the path length in meters, or inf if unreachable."""
        leg = self._lookup(a, b, blocked)
        return math.inf if leg is None else leg[0]

    def time(self, a, b, blocked=(), multipliers=None):
        """Return the travel time in tour seconds, with per-segment slowdowns applied."""
        leg = self._lookup(a, b, blocked)
        if leg is None:
            return math.inf
        length, seglens = leg
        if not multipliers or not seglens:
            return length * self.building.seconds_per_meter
        total = sum(seglens.values()) or 1.0
        factor = sum(m * multipliers.get(seg, 1.0) for seg, m in seglens.items()) / total
        return length * factor * self.building.seconds_per_meter
