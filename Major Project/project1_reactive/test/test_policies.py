"""Time monitor and policy tests for work package A4 (more in test_tour_planning.py)."""

import math
from pathlib import Path

from project1_reactive.tour.building import Building
from project1_reactive.tour.policies import (ARRIVED, BLOCKED, make_policy, POLICIES, START,
                                             TALK_DONE, TICK)
from project1_reactive.tour.scheduler import Scheduler
from project1_reactive.tour.time_monitor import (AHEAD, Assessment, BEHIND, CRITICAL, ON_TRACK,
                                                 TimeMonitor)
from project1_reactive.tour.tour_types import TourPlan, TourState
import pytest

BUILDING_FILE = Path(__file__).resolve().parent.parent / 'config' / 'building.yaml'


@pytest.fixture(scope='module')
def building():
    """Load the real building file once."""
    return Building.load(BUILDING_FILE)


@pytest.fixture
def scheduler(building):
    """Return a fresh Scheduler (policies keep state, so no sharing between tests)."""
    return Scheduler(building)


def entrance_state(building, minutes, **extra):
    """Return a tour state at the entrance with a budget in minutes."""
    x, y = building.entrance_xy
    return TourState(x=x, y=y, budget_s=minutes * 60.0, **extra)


class ScriptedScheduler:
    """Stand-in scheduler whose remaining_time follows a script (for the monitor)."""

    def __init__(self):
        """Start with nothing scripted."""
        self.remaining = 0.0
        self.core_remaining = 0.0

    def remaining_time(self, plan, state, core_only=False):
        """Return the scripted estimate."""
        return self.core_remaining if core_only else self.remaining


# --------------------------------------------------------------------------
# Time monitor
# --------------------------------------------------------------------------

def test_classify_follows_d6_thresholds():
    """Ahead >= +10% of the time left, on track down to -5%, then behind or critical."""
    monitor = TimeMonitor()
    left, budget = 1000.0, 1800.0
    assert monitor.classify(150.0, left, 1000.0, budget) == AHEAD
    assert monitor.classify(100.0, left, 1000.0, budget) == AHEAD
    assert monitor.classify(99.0, left, 1000.0, budget) == ON_TRACK
    assert monitor.classify(-50.0, left, 1000.0, budget) == ON_TRACK
    assert monitor.classify(-51.0, left, 1000.0, budget) == BEHIND
    assert monitor.classify(-51.0, left, 1801.0, budget) == CRITICAL


def test_scripted_timeline_gives_expected_mode_sequence():
    """A4 'done when': a scripted timeline produces the expected modes, with hysteresis."""
    monitor = TimeMonitor()
    sched = ScriptedScheduler()
    budget = 1800.0
    # (tour time, estimated time to finish, same with core talks only)
    timeline = [
        (0, 1700, 1500),     # on track (slack 100 = 5.6% of 1800)
        (60, 1500, 1300),    # ahead (slack 240 >= 10% of 1740): first check, held back
        (120, 1440, 1240),   # ahead again: second check -> mode change
        (180, 1750, 1500),   # behind (slack -130 < -5% of 1620 = -81): first check
        (240, 1700, 1440),   # behind (slack -140 < -78): second check -> mode change
        (300, 1700, 1600),   # critical (core-only finish 1900 > 1800): first check
        (360, 1500, 1500),   # critical again -> mode change
        (420, 1420, 1300),   # on track: first check
        (480, 1350, 1250),   # on track -> mode change
    ]
    modes, changes = [], []
    for t, rem, core in timeline:
        sched.remaining, sched.core_remaining = rem, core
        state = TourState(t_now=float(t), budget_s=budget)
        changed = monitor.mode_changed(monitor.assess(state, TourPlan(), sched))
        modes.append(monitor.mode)
        changes.append(changed)
    assert modes == [ON_TRACK, ON_TRACK, AHEAD, AHEAD, BEHIND, BEHIND, CRITICAL,
                     CRITICAL, ON_TRACK]
    assert sum(changes) == 4


def test_one_odd_check_does_not_change_the_mode():
    """A single check in another mode, then back: no mode change (hysteresis)."""
    monitor = TimeMonitor()
    for mode in (BEHIND, ON_TRACK, BEHIND, ON_TRACK):
        assert not monitor.mode_changed(Assessment(mode, 0.0, 0.0, 0.0))
    assert monitor.mode == ON_TRACK


def test_leg_is_off_needs_ten_percent_and_twenty_seconds():
    monitor = TimeMonitor()
    assert not monitor.leg_is_off(110.0, 100.0)      # only 10 s over
    assert not monitor.leg_is_off(325.0, 300.0)      # 25 s but only 8% over
    assert monitor.leg_is_off(131.0, 100.0)
    assert not monitor.leg_is_off(500.0, math.inf)


def test_learned_slowdown_decays_back_toward_one():
    """A multiplier of 2 halves its excess after 120 ln 2 tour seconds (tau = 120 s)."""
    monitor = TimeMonitor()
    mult = {'H_X': 2.0}
    monitor.decay(mult, 0.0)
    monitor.decay(mult, 120.0 * math.log(2.0))
    assert mult['H_X'] == pytest.approx(1.5)
    monitor.decay(mult, 10000.0)
    assert mult['H_X'] == pytest.approx(1.0, abs=1e-6)


# --------------------------------------------------------------------------
# Policies
# --------------------------------------------------------------------------

def test_all_policies_share_one_interface(building, scheduler):
    """A4 'done when': every policy runs through the same events and keeps its bookkeeping."""
    for name in POLICIES:
        policy = make_policy(name, Scheduler(building))
        state = entrance_state(building, 30)
        plan = policy.on_event(START, state)
        assert plan is not None and plan.items[-1].stop_id == 'END'
        for event, info in ((TICK, {'leg_elapsed_s': 1.0, 'leg_estimate_s': 50.0,
                                    'seg_lengths': {}}),
                            (ARRIVED, {'actual_s': 40.0, 'estimate_s': 45.0, 'seg_lengths': {}}),
                            (TALK_DONE, {}), (BLOCKED, {})):
            result = policy.on_event(event, state, info)
            assert result is None or result.items[-1].stop_id == 'END'
        assert policy.plan is not None
        assert isinstance(policy.replans, int)
        assert len(policy.planning_ms) >= 1
        assert policy.monitor is not None


def test_adaptive_uses_core_talks_when_behind(building, scheduler):
    """Behind: the replan keeps the stops it can but gives only core talks."""
    policy = make_policy('adaptive', scheduler)
    state = entrance_state(building, 45)
    start = policy.on_event(START, state)
    assert any(i.talk == 'full' for i in start.items)
    # Find a moment when the start plan is behind but still fits with core talks.
    for t in range(0, 2700, 10):
        late = entrance_state(building, 45, t_now=float(t))
        if policy.assess(late).mode == BEHIND:
            break
    else:
        pytest.fail('no behind moment found')
    for _ in range(2):                                 # hysteresis: two checks
        late.t_now += 6.0
        plan = policy.on_event(TICK, late, {'leg_elapsed_s': 0.0, 'leg_estimate_s': 60.0})
    assert plan is not None
    assert all(i.talk in ('core', 'none') for i in plan.items)


def test_adaptive_drops_optional_stops_when_critical(building, scheduler):
    """Critical: optional stops go first; required stops stay."""
    policy = make_policy('adaptive', scheduler)
    state = entrance_state(building, 30)
    policy.on_event(START, state)
    optional_before = [s for s in policy.plan.stop_ids() if not building.stops[s].required]
    # 20 of 30 minutes gone at the entrance with nothing visited: far behind.
    late = entrance_state(building, 30, t_now=1200.0)
    assert policy.assess(late).mode == CRITICAL
    plan = policy.on_event(BLOCKED, late)
    optional_after = [s for s in plan.stop_ids() if not building.stops[s].required]
    required = {s.id for s in building.stop_list() if s.required}
    assert len(optional_after) < len(optional_before)
    assert required <= set(plan.stop_ids())
    assert all(i.talk in ('core', 'none') for i in plan.items)


def test_no_more_than_one_tick_replan_in_five_seconds(building, scheduler):
    """Ticks that keep flipping the mode replan at most once per 5 tour seconds."""
    policy = make_policy('adaptive', scheduler)
    policy.on_event(START, entrance_state(building, 30))
    replan_times = []
    for k in range(60):                               # one tick per tour second
        # The clock moves on; the budget flips between hopeless and generous
        # every two ticks, so the mode would change constantly without limits.
        minutes = 12 if (k // 2) % 2 == 0 else 60
        state = entrance_state(building, minutes, t_now=100.0 + k)
        if policy.on_event(TICK, state, {'leg_elapsed_s': 0.0, 'leg_estimate_s': 60.0}):
            replan_times.append(state.t_now)
    assert replan_times, 'the flips should cause at least one replan'
    gaps = [b - a for a, b in zip(replan_times, replan_times[1:])]
    assert all(g >= 5.0 for g in gaps), gaps


def test_slow_leg_triggers_one_replan_and_learns(building, scheduler):
    """A leg running 50% and 30 s long replans once and records a slowdown."""
    policy = make_policy('adaptive', scheduler)
    state = entrance_state(building, 30)
    policy.on_event(START, state)
    before = policy.replans
    info = {'leg_elapsed_s': 90.0, 'leg_estimate_s': 60.0, 'seg_lengths': {'H_S1': 3.0}}
    state.t_now = 90.0
    assert policy.on_event(TICK, state, info) is not None
    assert policy.last_reason == 'slow_leg'
    assert state.leg_multiplier['H_S1'] > 1.0
    state.t_now = 92.0                                 # 2 s later: too soon to replan
    assert policy.on_event(TICK, state, info) is None
    assert policy.replans == before + 1


@pytest.mark.parametrize('name', ['fixed', 'adaptive', 'naive'])
def test_unreachable_stop_is_dropped(building, name):
    """Blocking both aisles into the south-east corner drops S10 instead of looping forever."""
    policy = make_policy(name, Scheduler(building))
    state = entrance_state(building, 45)
    policy.on_event(START, state)
    assert 'S10' in policy.plan.stop_ids()
    state.blocked = {'H_S2', 'H_E'}                    # S10 is now cut off
    plan = policy.on_event(BLOCKED, state)
    assert plan is not None
    assert 'S10' not in plan.stop_ids()
    assert all(math.isfinite(item.eta_s) for item in plan.items)


def test_fixed_policy_keeps_stops_and_talks_after_a_reroute(building, scheduler):
    """Fixed: a blockage changes the route, never the stops or the talk versions."""
    policy = make_policy('fixed', scheduler)
    state = entrance_state(building, 30)
    start = policy.on_event(START, state)
    talks = {i.stop_id: i.talk for i in start.items}
    state.visited = {start.stop_ids()[0]}
    state.blocked = {'H_X'}
    plan = policy.on_event(BLOCKED, state)
    assert plan.stop_ids() == [s for s in start.stop_ids() if s not in state.visited]
    assert all(talks[i.stop_id] == i.talk for i in plan.items)
    assert policy.on_event(ARRIVED, state, {}) is None
    assert policy.on_event(TICK, state, {}) is None
