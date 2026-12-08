"""
Building model loaded from ``config/building.yaml`` (work package A2).

The same file drives the Gazebo world (``tools/make_world.py``), so the
planning grid and the simulated building cannot disagree. Walls are solid
axis-aligned rectangles; the grid marks them occupied and then inflates them
by ``inflation_m`` (robot radius plus a margin), so a planned path through a
free cell keeps the whole robot clear of the walls.

A blocked hall segment is modeled as its ``block`` rectangle becoming a wall.
"""

import math
from pathlib import Path

import numpy as np
from project1_reactive.tour.tour_types import Stop
import yaml


class Building:
    """Walls, hall segments, stops and the inflated planning grid."""

    def __init__(self, data):
        """Build the model from the parsed YAML dict (use ``Building.load``)."""
        self.data = data
        self.name = data.get('name', 'building')
        self.time_scale = float(data.get('time_scale', 1.0))
        self.robot_speed = float(data.get('robot_speed_mps', 0.2))
        self.turn_overhead_s = float(data.get('turn_overhead_s', 0.0))
        self.reserve_fraction = float(data.get('reserve_fraction', 0.0))
        self.resolution = float(data.get('grid_resolution_m', 0.1))
        self.inflation = float(data.get('inflation_m', 0.27))
        self.budgets_min = list(data.get('budgets_min', [15, 30, 45]))
        b = data['bounds']
        self.x_min, self.y_min = float(b['x_min']), float(b['y_min'])
        self.x_max, self.y_max = float(b['x_max']), float(b['y_max'])
        self.width = int(round((self.x_max - self.x_min) / self.resolution))
        self.height = int(round((self.y_max - self.y_min) / self.resolution))
        self.walls = [tuple(w['rect']) for w in data['walls']]
        self.segments = {s['id']: s for s in data.get('segments', [])}
        self.stops = {}
        for s in data['stops']:
            self.stops[s['id']] = Stop(
                id=s['id'], name=s.get('name', s['id']), x=float(s['x']), y=float(s['y']),
                yaw=float(s.get('yaw', 0.0)), value=float(s['value']),
                required=bool(s.get('required', False)),
                core_talk_s=float(s['core_talk_s']), full_talk_s=float(s['full_talk_s']))
        ent = data['entrance']
        self.entrance_id = ent.get('stop', 'S1')
        self.entrance_xy = (float(ent['x']), float(ent['y']))
        spawn = data.get('spawn', ent)
        self.spawn = (float(spawn['x']), float(spawn['y']), float(spawn.get('yaw', 0.0)))
        self._base = self._rasterize(self.walls)
        self._grids = {}
        self._segment_index = self._index_segments()

    @classmethod
    def load(cls, path):
        """Read a building YAML file."""
        with open(Path(path), encoding='utf-8') as f:
            return cls(yaml.safe_load(f))

    # ------------------------------------------------------------------
    # Units
    # ------------------------------------------------------------------
    @property
    def seconds_per_meter(self):
        """Tour seconds needed to drive one meter at the planning speed (D5)."""
        return self.time_scale / self.robot_speed

    def to_cell(self, x, y):
        """Return the (row, col) grid cell that contains world point (x, y)."""
        col = int(math.floor((x - self.x_min) / self.resolution))
        row = int(math.floor((y - self.y_min) / self.resolution))
        return (min(max(row, 0), self.height - 1), min(max(col, 0), self.width - 1))

    def to_world(self, cell):
        """Return the world (x, y) of a cell's center."""
        row, col = cell
        return (self.x_min + (col + 0.5) * self.resolution,
                self.y_min + (row + 0.5) * self.resolution)

    # ------------------------------------------------------------------
    # Grids
    # ------------------------------------------------------------------
    def _rect_slices(self, rect):
        """Return the (row, col) slices of the cells a rectangle overlaps."""
        x0, y0, x1, y1 = rect
        r = self.resolution
        c0 = int(math.floor((x0 - self.x_min) / r + 1e-9))
        c1 = int(math.ceil((x1 - self.x_min) / r - 1e-9))
        r0 = int(math.floor((y0 - self.y_min) / r + 1e-9))
        r1 = int(math.ceil((y1 - self.y_min) / r - 1e-9))
        return slice(max(r0, 0), max(r1, 0)), slice(max(c0, 0), max(c1, 0))

    def _rasterize(self, rects):
        """Return a bool grid with the rectangles marked occupied (not inflated)."""
        occ = np.zeros((self.height, self.width), dtype=bool)
        for rect in rects:
            occ[self._rect_slices(rect)] = True
        return occ

    def _inflate(self, occ):
        """Grow occupied cells by the inflation radius (a disc), without SciPy."""
        radius = int(math.ceil(self.inflation / self.resolution))
        out = occ.copy()
        rows, cols = np.nonzero(occ)
        if rows.size == 0:
            return out
        h, w = occ.shape
        for dr in range(-radius, radius + 1):
            for dc in range(-radius, radius + 1):
                if dr * dr + dc * dc > radius * radius:
                    continue
                rr = rows + dr
                cc = cols + dc
                ok = (rr >= 0) & (rr < h) & (cc >= 0) & (cc < w)
                out[rr[ok], cc[ok]] = True
        return out

    def grid(self, blocked=()):
        """Return the inflated occupancy grid with the given segments blocked (cached)."""
        key = frozenset(blocked)
        if key not in self._grids:
            occ = self._base.copy()
            for seg_id in key:
                occ[self._rect_slices(self.segments[seg_id]['block'])] = True
            self._grids[key] = self._inflate(occ)
        return self._grids[key]

    def stays_connected(self, blocked=(), min_cells=20):
        """Return True if the free space is still one piece with ``blocked`` segments blocked."""
        grid = self.grid(blocked)
        seen = np.zeros_like(grid)
        pieces = 0
        h, w = grid.shape
        for r0, c0 in zip(*np.nonzero(~grid)):
            if seen[r0, c0]:
                continue
            stack = [(r0, c0)]
            seen[r0, c0] = True
            size = 0
            while stack:
                r, c = stack.pop()
                size += 1
                for rr, cc in ((r + 1, c), (r - 1, c), (r, c + 1), (r, c - 1)):
                    if 0 <= rr < h and 0 <= cc < w and not grid[rr, cc] and not seen[rr, cc]:
                        seen[rr, cc] = True
                        stack.append((rr, cc))
            if size >= min_cells:
                pieces += 1
        return pieces <= 1

    def is_free(self, x, y, blocked=()):
        """Return True if the robot can stand at (x, y)."""
        return not self.grid(blocked)[self.to_cell(x, y)]

    # ------------------------------------------------------------------
    # Segments
    # ------------------------------------------------------------------
    def _index_segments(self):
        """Return a grid of segment indices (-1 = none) for fast lookup."""
        index = np.full((self.height, self.width), -1, dtype=np.int16)
        self._segment_ids = list(self.segments)
        for i, seg_id in enumerate(self._segment_ids):
            index[self._rect_slices(self.segments[seg_id]['area'])] = i
        return index

    def segment_at(self, x, y):
        """Return the id of the hall segment that contains (x, y), or None."""
        i = int(self._segment_index[self.to_cell(x, y)])
        return self._segment_ids[i] if i >= 0 else None

    def block_center(self, seg_id):
        """Return the center (x, y) of a segment's blockage rectangle."""
        x0, y0, x1, y1 = self.segments[seg_id]['block']
        return ((x0 + x1) / 2.0, (y0 + y1) / 2.0)

    def distance_to_block(self, x, y, seg_id):
        """Return the distance from (x, y) to the edge of a segment's blockage rectangle."""
        x0, y0, x1, y1 = self.segments[seg_id]['block']
        dx = max(x0 - x, 0.0, x - x1)
        dy = max(y0 - y, 0.0, y - y1)
        return math.hypot(dx, dy)

    def stop_list(self):
        """Return the stops in file order."""
        return list(self.stops.values())
