"""
Orienteering scheduler (work package A3) -- TO IMPLEMENT.

Choose which stops to visit, in what order and with which talk version, to
maximize tour value within the time left (decision D2):

    maximize   sum(value of stops whose core talk is finished)
               + full_bonus * sum(value of stops given the full talk)
    subject to travel + talks + per-stop overhead + reserve <= time left

Steps from the project plan (A3), run from ANY tour state so the same code
serves replanning:

1. Required stops: cheapest insertion between the robot ('POS') and 'END',
   then 2-opt. If they do not fit with core talks, return feasible=False.
2. Optional stops: insert the stop with the best value / extra time at its
   cheapest position while the plan still fits.
3. 2-opt over the whole sequence, then try step 2 once more.
4. Talk extension: switch chosen stops from core to full, best bonus per
   extra second first, while time remains.

Break ties by stop id so the same input always gives the same plan.
Keep the names and signatures below: sim.py, policies.py, tour_manager.py
and the tools call them.
"""

from project1_reactive.tour.astar import TravelModel


class Scheduler:
    """Plan tours over a building with a shared travel-time model."""

    def __init__(self, building, travel=None, full_bonus=0.5, allow_full=True):
        """``full_bonus``: extra value for a full talk, as a fraction of the stop's value."""
        self.building = building
        self.travel = travel if travel is not None else TravelModel(building)
        self.full_bonus = full_bonus
        self.allow_full = allow_full
        self.overhead = building.turn_overhead_s

    def route_time(self, seq, state, start='POS'):
        """Return the travel time (tour s) of start -> seq... -> 'END' for this state."""
        raise NotImplementedError('A3: route_time')

    def plan_time(self, seq, talks, state, start='POS'):
        """Return travel + talks + overhead (tour s); ``talks`` maps stop id -> 'core'/'full'."""
        raise NotImplementedError('A3: plan_time')

    def two_opt(self, seq, state, start='POS'):
        """Return ``seq`` improved by 2-opt (travel time never increases)."""
        raise NotImplementedError('A3: two_opt')

    def plan(self, state, allow_full=None, reserve_s=None):
        """
        Return the best ``TourPlan`` found from ``state`` (a TourState).

        ``reserve_s`` defaults to ``building.reserve_fraction * state.budget_s``.
        Fill each PlanItem's ``eta_s`` and ``travel_s``, end with
        ``PlanItem('END', 'none')``, and set ``planning_ms`` (time.perf_counter).
        """
        raise NotImplementedError('A3: plan')

    def fixed_plan(self, seq, talks, state):
        """Return a plan that keeps a given order and talks (fixed/naive policies, re-routing)."""
        raise NotImplementedError('A3: fixed_plan')

    def remaining_time(self, plan, state, core_only=False):
        """
        Estimate the tour seconds from now to the end of ``plan``.

        Use ``state.leg_remaining_s`` for the current leg when it is not NaN.
        ``core_only=True``: as if every remaining talk were the core talk
        (the time monitor uses this to tell 'behind' from 'critical').
        """
        raise NotImplementedError('A3: remaining_time')
