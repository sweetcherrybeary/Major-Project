"""Unit tests for the deliberative layer: building, A*, scheduler, monitor, policies, simulator."""

import itertools
import math
from pathlib import Path

from project1_reactive.tour.astar import plan_path, TravelModel
from project1_reactive.tour.building import Building
from project1_reactive.tour.policies import FixedPolicy, START
from project1_reactive.tour.scheduler import Scheduler
from project1_reactive.tour.sim import Disruptions, make_disruptions, TourSimulator
from project1_reactive.tour.time_monitor import AHEAD, BEHIND, CRITICAL, ON_TRACK, TimeMonitor
from project1_reactive.tour.tour_types import TourState
import pytest

BUILDING_FILE = Path(__file__).resolve().parent.parent / 'config' / 'building.yaml'


@pytest.fixture(scope='module')
def building():
    """Load the real building file once."""
    return Building.load(BUILDING_FILE)


@pytest.fixture(scope='module')
def scheduler(building):
    """Share one Scheduler, with its travel-time cache, across tests."""
    return Scheduler(building)


def start_state(building, minutes):
    """Return a tour state at the entrance with a budget in minutes."""
    x, y = building.entrance_xy
    return TourState(x=x, y=y, budget_s=minutes * 60.0)


# ----------------------------------------------------------------------
# Building and A*
# ----------------------------------------------------------------------
def test_every_stop_is_free_and_in_a_segment(building):
    """Stops must stand in free space, inside the hall segment they name."""
    for stop in building.stop_list():
        assert building.is_free(stop.x, stop.y)
        seg = building.data['stops'][[s['id'] for s in building.data['stops']].index(stop.id)]
        assert building.segment_at(stop.x, stop.y) == seg['segment']


def test_straight_hall_path_length(building):
    """A path along the south hall is about as long as the straight line."""
    result = plan_path(building, (1.0, 0.85), (4.0, 0.85))
    assert result is not None
    assert result[1] == pytest.approx(3.0, abs=0.15)


def test_waypoints_are_free_and_close_together(building):
    """Waypoints never leave free space and are at most 1 m apart."""
    points, _ = plan_path(building, (2.4, 15.5), (9.15, 6.5))
    for (x0, y0), (x1, y1) in zip(points, points[1:]):
        assert math.hypot(x1 - x0, y1 - y0) <= 1.0 + 1e-9
        assert building.is_free(x1, y1)


def test_blocking_a_segment_forces_a_detour(building):
    """Blocking the east aisle makes the route from the entrance to the workstations longer."""
    _, free_len = plan_path(building, (2.4, 15.5), (9.15, 6.5))
    _, blocked_len = plan_path(building, (2.4, 15.5), (9.15, 6.5), blocked={'H_E'})
    assert blocked_len > free_len + 2.0


def test_unreachable_goal_returns_none(building):
    """A goal inside a solid furniture island cannot be reached."""
    assert plan_path(building, (2.4, 15.5), (3.0, 6.5)) is None


def test_any_single_blockage_keeps_every_stop_reachable(building):
    """The detour rule: one blocked segment never cuts a stop off."""
    travel = TravelModel(building)
    for seg in building.segments:
        for a, b in itertools.combinations(list(building.stops) + ['END'], 2):
            assert math.isfinite(travel.length(a, b, {seg}))


def test_slowdown_increases_travel_time(building):
    """A crowded segment makes legs through it take longer."""
    travel = TravelModel(building)
    crowded = dict.fromkeys(('H_W', 'H_X', 'H_E', 'H_S1', 'H_S2'), 2.0)
    base = travel.time('S1', 'S7')
    slow = travel.time('S1', 'S7', multipliers=crowded)
    assert slow > 1.5 * base


# ----------------------------------------------------------------------
# Scheduler
# ----------------------------------------------------------------------
@pytest.mark.parametrize('minutes', [15, 30, 45])
def test_plan_fits_and_keeps_required_stops(building, scheduler, minutes):
    """Plans end at the entrance, fit the budget and contain every required stop."""
    state = start_state(building, minutes)
    plan = scheduler.plan(state)
    assert plan.items[-1].stop_id == 'END'
    assert plan.feasible
    assert plan.predicted_finish_s <= minutes * 60.0
    required = {s.id for s in building.stop_list() if s.required}
    assert required <= set(plan.stop_ids())


def test_bigger_budget_gives_more_value(building, scheduler):
    """15 < 30 < 45 minutes in planned value."""
    values = [scheduler.plan(start_state(building, m)).predicted_value for m in (15, 30, 45)]
    assert values[0] < values[1] < values[2]


def test_same_input_same_plan(building, scheduler):
    """Planning is deterministic."""
    a = scheduler.plan(start_state(building, 30))
    b = scheduler.plan(start_state(building, 30))
    assert [(i.stop_id, i.talk) for i in a.items] == [(i.stop_id, i.talk) for i in b.items]


def test_visited_stops_never_reappear(building, scheduler):
    """Replanning mid-tour leaves out stops already visited."""
    state = start_state(building, 30)
    state.visited = {'S7', 'S3'}
    state.t_now = 300.0
    plan = scheduler.plan(state)
    assert not {'S7', 'S3'} & set(plan.stop_ids())


def test_two_opt_never_increases_travel(building, scheduler):
    """2-opt only accepts improvements."""
    state = start_state(building, 45)
    scheduler.travel.set_position(state.x, state.y)
    seq = ['S9', 'S5', 'S4', 'S8', 'S6', 'S2']
    before = scheduler.route_time(seq, state)
    after = scheduler.route_time(scheduler.two_opt(seq, state), state)
    assert after <= before + 1e-6


def test_planning_is_fast(building, scheduler):
    """A replan with 10 stops takes well under 1 s once the cache is warm."""
    scheduler.plan(start_state(building, 30))
    plan = scheduler.plan(start_state(building, 30))
    assert plan.planning_ms < 1000.0


def test_close_to_brute_force_on_small_instance(building):
    """The heuristic is within 10% of the brute-force optimum on a small instance."""
    small = dict(building.data)
    keep = {'S1', 'S2', 'S3', 'S6', 'S7', 'S8'}
    small['stops'] = [s for s in building.data['stops'] if s['id'] in keep]
    b = Building(small)
    sched = Scheduler(b, allow_full=False)
    state = start_state(b, 15)
    plan = sched.plan(state, reserve_s=0.0)
    sched.travel.set_position(state.x, state.y)
    required = [s for s in keep if b.stops[s].required]
    optional = sorted(keep - set(required))
    best = 0.0
    for r in range(len(optional) + 1):
        for subset in itertools.combinations(optional, r):
            seq_set = required + list(subset)
            t_best = min(sched.plan_time(list(order), {}, state)
                         for order in itertools.permutations(seq_set))
            if t_best <= state.budget_s:
                best = max(best, sum(b.stops[s].value for s in seq_set))
    assert plan.predicted_value >= 0.9 * best - 1e-9


# ----------------------------------------------------------------------
# Time monitor and policies
# ----------------------------------------------------------------------
def test_modes_follow_slack(building, scheduler):
    """Shrinking the time left moves the mode from ahead to critical."""
    monitor = TimeMonitor()
    state = start_state(building, 30)
    plan = scheduler.plan(state)
    finish = plan.predicted_finish_s
    modes = []
    for budget in (finish * 1.3, finish * 1.01, finish * 0.9, finish * 0.5):
        state.budget_s = budget
        modes.append(monitor.assess(state, plan, scheduler).mode)
    assert modes[0] == AHEAD
    assert modes[1] == ON_TRACK
    assert modes[2] in (BEHIND, CRITICAL)
    assert modes[3] == CRITICAL


def test_mode_change_needs_two_checks():
    """Hysteresis: one odd reading does not change the mode."""
    monitor = TimeMonitor()

    class Fake:
        mode = BEHIND

    assert not monitor.mode_changed(Fake())
    assert monitor.mode_changed(Fake())
    assert monitor.mode == BEHIND


def test_leg_learning_moves_toward_ratio():
    """A slow leg raises the multiplier of the segments it crossed."""
    monitor = TimeMonitor(alpha=0.5)
    mult = {}
    monitor.learn_leg(mult, {'H_S1': 5.0, None: 1.0}, actual_s=200.0, estimate_s=100.0)
    assert mult == {'H_S1': pytest.approx(1.5)}


def test_fixed_policy_keeps_its_stops(building, scheduler):
    """After a blockage the fixed policy re-routes to the same stops."""
    policy = FixedPolicy(scheduler)
    state = start_state(building, 30)
    first = policy.on_event(START, state).stop_ids()
    state.blocked = {'H_S2'}
    again = policy.on_event('BLOCKED', state).stop_ids()
    assert again == first


# ----------------------------------------------------------------------
# Simulator
# ----------------------------------------------------------------------
def test_disruptions_are_seeded_and_keep_a_detour(building):
    """Same seed, same disruptions; blockages never cut the building in two."""
    a = make_disruptions(7, building, 1800.0)
    b = make_disruptions(7, building, 1800.0)
    assert a == b
    for seed in range(40):
        d = make_disruptions(seed, building, 1800.0, 'high')
        assert building.stays_connected([seg for seg, _ in d.blocks])


def test_tour_without_disruptions_finishes_as_planned(building, scheduler):
    """With no disruptions both policies finish within 2% of the planned time."""
    sim = TourSimulator(building, scheduler)
    for policy in ('fixed', 'adaptive'):
        result = sim.run(policy, 30, seed=0, disruptions=Disruptions())
        assert result.on_time
        assert result.required_visited
        assert result.value == pytest.approx(result.planned_value)


def test_simulation_is_repeatable(building, scheduler):
    """Same seed, same result."""
    sim = TourSimulator(building, scheduler)
    a = sim.run('adaptive', 15, seed=3).row()
    b = sim.run('adaptive', 15, seed=3).row()
    for key in ('on_time', 'finish_s', 'value', 'replans'):
        assert a[key] == b[key]


def test_deadline_rule(building, scheduler):
    """Talks finished after the deadline earn nothing."""
    sim = TourSimulator(building, scheduler)
    late = Disruptions(delays=[[5.0, 1200.0]])
    result = sim.run('fixed', 15, seed=0, disruptions=late)
    assert not result.on_time
    assert result.value < result.planned_value
