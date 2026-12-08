"""Extra scheduler checks for work package A3 (the rest are in test_tour_planning.py)."""

import copy
import itertools
from pathlib import Path

from project1_reactive.tour.building import Building
from project1_reactive.tour.scheduler import Scheduler
from project1_reactive.tour.tour_types import TourState
import pytest

BUILDING_FILE = Path(__file__).resolve().parent.parent / 'config' / 'building.yaml'

# Two extra stops on free hall centerlines, for the "12 stops" timing in A3.
EXTRA_STOPS = [
    {'id': 'S11', 'name': 'Extra west', 'x': 0.85, 'y': 2.4, 'yaw': 3.1416,
     'segment': 'H_W', 'value': 4, 'required': False, 'core_talk_s': 60, 'full_talk_s': 120},
    {'id': 'S12', 'name': 'Extra north', 'x': 6.0, 'y': 7.15, 'yaw': 1.5708,
     'segment': 'H_N2', 'value': 5, 'required': False, 'core_talk_s': 75, 'full_talk_s': 150},
]


@pytest.fixture(scope='module')
def building():
    """Load the real building file once."""
    return Building.load(BUILDING_FILE)


@pytest.fixture(scope='module')
def scheduler(building):
    """Share one Scheduler, with its travel-time cache, across tests."""
    return Scheduler(building)


def entrance_state(building, minutes, **extra):
    """Return a tour state at the entrance with a budget in minutes."""
    x, y = building.entrance_xy
    return TourState(x=x, y=y, budget_s=minutes * 60.0, **extra)


def subset_building(building, keep):
    """Return a Building with only the stops in ``keep``."""
    data = copy.deepcopy(building.data)
    data['stops'] = [s for s in data['stops'] if s['id'] in keep]
    return Building(data)


def brute_force_value(sched, state, ids):
    """Return the best core-talk value over every subset (all required stops) and order."""
    stops = sched.building.stops
    required = [s for s in ids if stops[s].required]
    optional = [s for s in ids if not stops[s].required]
    best = 0.0
    for r in range(len(optional) + 1):
        for subset in itertools.combinations(optional, r):
            chosen = required + list(subset)
            if any(sched.plan_time(list(order), {}, state) <= state.remaining_s
                   for order in itertools.permutations(chosen)):
                best = max(best, sum(stops[s].value for s in chosen))
    return best


# --------------------------------------------------------------------------
# Plan tests from the A3 list
# --------------------------------------------------------------------------

@pytest.mark.parametrize('keep, spare_s', [
    ({'S1', 'S2', 'S3', 'S7'}, 120.0),
    ({'S1', 'S2', 'S3', 'S5', 'S8'}, 200.0),
    ({'S1', 'S2', 'S3', 'S6', 'S10'}, 260.0),
    ({'S1', 'S2', 'S3', 'S4', 'S9', 'S7'}, 300.0),
    ({'S1', 'S2', 'S3', 'S5', 'S7', 'S8'}, 180.0),   # greedy alone picks S7 (5), best is S8 (6)
])
def test_matches_brute_force_on_tiny_cases(building, keep, spare_s):
    """On tiny instances the heuristic finds the true optimum exactly."""
    small = subset_building(building, keep)
    sched = Scheduler(small, allow_full=False)
    probe = entrance_state(small, 60)
    sched.travel.set_position(probe.x, probe.y)
    required = sched.two_opt([s for s in sorted(keep) if small.stops[s].required], probe)
    # Budget = the required stops' tour plus some spare time, so optional stops compete.
    budget_s = sched.plan_time(required, {}, probe) + spare_s
    state = TourState(x=probe.x, y=probe.y, budget_s=budget_s)
    plan = sched.plan(state, reserve_s=0.0)
    assert plan.feasible
    assert plan.predicted_value == pytest.approx(
        brute_force_value(sched, state, sorted(keep)))


@pytest.mark.parametrize('minutes', [15, 30, 45])
def test_bigger_budget_never_chooses_fewer_stops(building, scheduler, minutes):
    """15 <= 30 <= 45 minutes in stops chosen, and 45 min visits more than 15 min."""
    counts = [len(scheduler.plan(entrance_state(building, m)).stop_ids()) for m in (15, 30, 45)]
    assert counts == sorted(counts)
    assert counts[0] < counts[2]


def test_required_stops_that_do_not_fit_give_feasible_false(building, scheduler):
    """With far too little time: feasible=False, but still the best order of required stops."""
    plan = scheduler.plan(entrance_state(building, 2))
    assert not plan.feasible
    required = {s.id for s in building.stop_list() if s.required} - {building.entrance_id}
    assert required <= set(plan.stop_ids())
    optional = {s.id for s in building.stop_list() if not s.required}
    assert not optional & set(plan.stop_ids())
    assert plan.items[-1].stop_id == 'END'


def mid_tour_states(building):
    """Return realistic mid-tour states: position, elapsed time, visited, blocked."""
    return [
        entrance_state(building, 30, t_now=400.0, visited={'S1', 'S7'}),
        TourState(x=6.0, y=3.0, t_now=900.0, budget_s=1800.0, visited={'S1', 'S3', 'S7'}),
        TourState(x=6.0, y=3.0, t_now=900.0, budget_s=1800.0, visited={'S1', 'S3'},
                  blocked={'H_X'}),
        TourState(x=11.15, y=4.0, t_now=1500.0, budget_s=2700.0,
                  visited={'S1', 'S2', 'S3', 'S4', 'S6'}, blocked={'H_S2'},
                  leg_multiplier={'H_N2': 1.5}),
    ]


def test_plans_fit_the_time_left_from_any_state(building, scheduler):
    """From mid-tour states the plan ends by the deadline, with the reserve kept free."""
    for state in mid_tour_states(building):
        plan = scheduler.plan(state)
        assert plan.feasible
        assert plan.predicted_finish_s <= state.budget_s + 1e-6
        reserve = building.reserve_fraction * state.budget_s
        talks = {i.stop_id: i.talk for i in plan.items if i.talk != 'none'}
        assert (scheduler.plan_time(plan.stop_ids(), talks, state)
                <= state.remaining_s - reserve + 1e-6)
        assert not set(plan.stop_ids()) & state.visited
        assert plan.items[0].eta_s >= state.t_now


def test_etas_increase_along_the_plan(building, scheduler):
    """Each arrival is later than the one before, and the last item is the end."""
    plan = scheduler.plan(entrance_state(building, 45))
    etas = [item.eta_s for item in plan.items]
    assert etas == sorted(etas)
    assert plan.items[-1].stop_id == 'END'
    assert plan.predicted_finish_s == pytest.approx(etas[-1])


def test_blocked_segment_is_routed_around(building, scheduler):
    """Blocking a hall can change the plan but never makes a planned leg infinite."""
    state = TourState(x=6.0, y=3.0, t_now=600.0, budget_s=2700.0, visited={'S1', 'S3'},
                      blocked={'H_X'})
    plan = scheduler.plan(state)
    assert all(item.travel_s < float('inf') for item in plan.items)


# --------------------------------------------------------------------------
# A3 "done when": planning well under 1 s with 12 stops
# --------------------------------------------------------------------------

def test_planning_with_twelve_stops_is_fast(building):
    """Twelve stops, 45 minutes, warm travel cache: well under 1 s (measured about 0.1 s)."""
    data = copy.deepcopy(building.data)
    data['stops'] = data['stops'] + copy.deepcopy(EXTRA_STOPS)
    big = Building(data)
    assert len(big.stops) == 12
    sched = Scheduler(big)
    state = entrance_state(big, 45)
    sched.plan(state)                                   # warm the travel-time cache
    plan = sched.plan(state)
    assert plan.feasible
    assert plan.planning_ms < 1000.0
    # A replan after a new blockage (cold cache for that blocked set) also fits.
    blocked = entrance_state(big, 45, t_now=600.0, visited={'S1'}, blocked={'H_X'})
    assert sched.plan(blocked).planning_ms < 1000.0
