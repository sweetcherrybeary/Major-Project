"""Data types shared by the scheduler, the policies, the simulator and the ROS nodes."""

from dataclasses import dataclass, field
import math


@dataclass(frozen=True)
class Stop:
    """One stop on the tour: where the robot stands, what it is worth, how long it talks."""

    id: str  # noqa: A003 (field name used throughout the tour code)
    name: str
    x: float
    y: float
    yaw: float
    value: float
    required: bool
    core_talk_s: float
    full_talk_s: float

    def talk_s(self, talk):
        """Return the talk length in tour seconds for ``'core'`` or ``'full'``."""
        return self.full_talk_s if talk == 'full' else self.core_talk_s

    def talk_value(self, talk, full_bonus=0.5):
        """Return the value earned by finishing this talk (D2)."""
        return self.value * (1.0 + full_bonus) if talk == 'full' else self.value


@dataclass
class PlanItem:
    """One step of a plan: go to ``stop_id`` and give the ``talk`` there."""

    stop_id: str
    talk: str = 'core'          # 'core', 'full' or 'none' (the end of the tour)
    eta_s: float = 0.0          # planned arrival, on the tour clock
    travel_s: float = 0.0       # planned travel time of the leg that reaches it


@dataclass
class TourPlan:
    """An ordered plan from the robot's position; the last item is the end stop."""

    items: list = field(default_factory=list)
    predicted_value: float = 0.0
    predicted_finish_s: float = 0.0
    feasible: bool = True
    planning_ms: float = 0.0

    def stop_ids(self):
        """Return the stop ids in order, without the end item."""
        return [item.stop_id for item in self.items if item.talk != 'none']

    def next_item(self):
        """Return the first item, or None for an empty plan."""
        return self.items[0] if self.items else None


@dataclass
class TourState:
    """What the deliberative layer knows at one moment of the tour."""

    t_now: float = 0.0                       # tour clock (s)
    x: float = 0.0
    y: float = 0.0
    budget_s: float = 0.0                    # tour length T (s)
    visited: set = field(default_factory=set)        # stops whose talk was given
    blocked: set = field(default_factory=set)        # segment ids known to be blocked
    leg_multiplier: dict = field(default_factory=dict)  # segment id -> slowdown (>= 1 slower)
    at_stop: str = ''                        # stop the robot stands at, '' while driving
    leg_remaining_s: float = math.nan        # estimate for the rest of the current leg

    @property
    def remaining_s(self):
        """Return the time left before the deadline (may be negative)."""
        return self.budget_s - self.t_now
