"""
Paths and travel times on the building grid (work package A2) -- TO IMPLEMENT.

The rest of the code already calls these functions, so keep the names and
signatures. Steps from the project plan (A2):

1. ``Building.grid(blocked)`` (building.py, already written) gives the
   inflated occupancy grid: a NumPy bool array, True = occupied. Use
   ``building.to_cell(x, y)`` / ``building.to_world(cell)`` to convert.
2. 8-connected A* with an octile-distance heuristic and ``heapq``; a diagonal
   step must not cut a corner (both orthogonal neighbors free).
3. Shortcut the cell path with a line-of-sight check, then resample so
   waypoints are at most 1 m apart.
4. Travel time = path length x ``building.seconds_per_meter`` x the
   length-weighted slowdown of the hall segments the path crosses.
5. Benchmark one call: it must be well under 100 ms (0.1 m grid).

Lengths are meters; times are tour seconds. The tests in
test/test_tour_planning.py say when it is done.
"""


def polyline_length(points):
    """Return the length in meters of a polyline [(x, y), ...]."""
    raise NotImplementedError('A2: polyline_length')


def plan_path(building, start_xy, goal_xy, blocked=(), max_step=1.0):
    """
    Plan a path in world (building) coordinates.

    Returns ``(waypoints, length_m)``: waypoints start at ``start_xy``, end
    exactly at ``goal_xy`` and are at most ``max_step`` m apart. ``blocked``
    is a set of hall segment ids to treat as walls. Returns None if the goal
    cannot be reached.
    """
    raise NotImplementedError('A2: plan_path')


def segment_lengths(building, points, step=0.1):
    """
    Return {segment id or None: meters} for a polyline.

    Sample the polyline every ``step`` m and look each sample up with
    ``building.segment_at(x, y)``; None = outside every hall segment.
    """
    raise NotImplementedError('A2: segment_lengths')


class TravelModel:
    """
    Travel times between named points: the robot (``'POS'``), the stops and ``'END'``.

    ``'END'`` is ``building.entrance_xy``; stop ids are ``building.stops``.
    Cache stop-to-stop results per set of blocked segments (one Dijkstra per
    source gives every target at once); recompute the robot's row only when
    ``set_position`` is called with a new position or blocked set.
    """

    END = 'END'
    POS = 'POS'

    def __init__(self, building):
        """Create the model for a building."""
        self.building = building

    def set_position(self, x, y, blocked=()):
        """Set the robot's position (building frame) used for the ``'POS'`` row."""
        raise NotImplementedError('A2: TravelModel.set_position')

    def length(self, a, b, blocked=()):
        """Return the path length in meters between two named points, or inf."""
        raise NotImplementedError('A2: TravelModel.length')

    def time(self, a, b, blocked=(), multipliers=None):
        """
        Return the travel time in tour seconds, or inf if unreachable.

        ``multipliers``: {segment id: slowdown}, e.g. 1.5 = that hall is 50%
        slower; apply it to the part of the path inside each segment.
        """
        raise NotImplementedError('A2: TravelModel.time')
