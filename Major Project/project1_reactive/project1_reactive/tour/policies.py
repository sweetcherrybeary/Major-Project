"""
Tour policies (work package A4).

All policies share one interface, ``on_event(event, state, info)``, used the
same way by the headless simulator (sim.py) and the ROS tour manager. It
returns a new ``TourPlan`` when the plan changes, or None to keep the current
one. Events: START, ARRIVED, TALK_DONE, BLOCKED, TICK.

``info`` carries, for ARRIVED: ``actual_s``, ``estimate_s``, ``seg_lengths``;
for TICK: ``leg_elapsed_s``, ``leg_estimate_s``, ``seg_lengths``.

* ``FixedPolicy``    -- plan once at START; on BLOCKED re-route to the same
                        remaining stops with the same talks (decision D8).
* ``AdaptivePolicy`` -- replan on START, ARRIVED, BLOCKED, and on a TICK when
                        the mode changed or the leg runs clearly long (D10).
* ``NaivePolicy``    -- every stop in file order with core talks (robot testing).

Mode to action (A4 step 2). A replan runs the scheduler with the time left,
so the mode only decides how much it may spend on talks:

* ahead / on track -- full talks allowed: the scheduler extends talks or adds
  a stop when there is room, and otherwise keeps the plan;
* behind / critical -- core talks only: upcoming talks shrink to core, and if
  even that does not fit the scheduler leaves out the optional stops with the
  lowest value per minute (required stops always stay).

A talk in progress is never cut: both callers send TICK and BLOCKED only
while driving, and a plan's first item is the stop the robot is heading to.

Replan limits (D10): TICK-triggered replans (mode change, slow leg) are at
least 5 tour seconds apart and a mode change must hold for 2 checks. ARRIVED
and BLOCKED always replan, because the robot needs a decision right then.

A stop that can no longer be reached (every route blocked) is dropped by all
policies instead of being retried forever.

Every policy keeps these attributes up to date, because the simulator and
the tour manager read them: ``plan`` (current TourPlan), ``replans`` (int),
``planning_ms`` (list of each plan's planning_ms), ``last_reason`` (str),
``monitor`` (TimeMonitor). The simulator pops visited items off ``plan.items``.
"""

import math

from project1_reactive.tour.time_monitor import AHEAD, ON_TRACK, TimeMonitor

START = 'START'
ARRIVED = 'ARRIVED'
TALK_DONE = 'TALK_DONE'
BLOCKED = 'BLOCKED'
TICK = 'TICK'


class Policy:
    """Base class: holds the scheduler, the current plan and a log of replans."""

    name = 'policy'

    def __init__(self, scheduler, monitor=None):
        """Use ``scheduler`` for planning; ``monitor`` defaults to a TimeMonitor."""
        self.scheduler = scheduler
        self.monitor = monitor if monitor is not None else TimeMonitor()
        self.plan = None
        self.replans = 0
        self.planning_ms = []
        self.last_reason = ''

    def on_event(self, event, state, info=None):
        """Handle one event; return a new TourPlan or None."""
        raise NotImplementedError

    def assess(self, state):
        """Return the monitor's Assessment of the current plan."""
        return self.monitor.assess(state, self.plan, self.scheduler)

    def _record(self, plan, reason, state):
        """Store a new plan and its bookkeeping."""
        self.plan = plan
        self.planning_ms.append(plan.planning_ms)
        self.last_reason = reason
        self.monitor.last_replan_t = state.t_now
        return plan

    def _reachable(self, seq, state):
        """Keep only the stops of ``seq`` that can still be reached and left (in order)."""
        travel = self.scheduler.travel
        travel.set_position(state.x, state.y, state.blocked)
        return [s for s in seq
                if s not in state.visited
                and math.isfinite(travel.time('POS', s, state.blocked))
                and math.isfinite(travel.time(s, 'END', state.blocked))]


class FixedPolicy(Policy):
    """Plan once; keep the stops and talks; re-route around blocked halls only."""

    name = 'fixed'

    def on_event(self, event, state, info=None):
        """Plan at START; on BLOCKED, re-route to the same remaining stops."""
        if event == START:
            plan = self.scheduler.plan(state)
            self._seq = plan.stop_ids()
            self._talks = {i.stop_id: i.talk for i in plan.items}
            return self._record(plan, 'start', state)
        if event == BLOCKED:
            seq = self._reachable(self._seq, state)
            plan = self.scheduler.fixed_plan(seq, self._talks, state)
            self.replans += 1
            return self._record(plan, 'reroute', state)
        return None


class AdaptivePolicy(Policy):
    """Replan with the scheduler whenever the monitor or the robot says so."""

    name = 'adaptive'

    def on_event(self, event, state, info=None):
        """Replan on START, ARRIVED, BLOCKED, and on TICKs that show trouble."""
        info = info or {}
        self.monitor.decay(state.leg_multiplier, state.t_now)
        if event == START:
            plan = self.scheduler.plan(state)
            self.monitor.mode = self.monitor.assess(state, plan, self.scheduler).mode
            return self._record(plan, 'start', state)
        if event == ARRIVED:
            if 'seg_lengths' in info:
                self.monitor.learn_leg(state.leg_multiplier, info['seg_lengths'],
                                       info.get('actual_s', 0.0), info.get('estimate_s', 0.0))
            return self._replan(state, 'arrived')
        if event == BLOCKED:
            return self._replan(state, 'blocked')
        if event == TICK and self.plan is not None:
            assessment = self.assess(state)
            changed = self.monitor.mode_changed(assessment)
            leg_off = self.monitor.leg_is_off(info.get('leg_elapsed_s', 0.0),
                                              info.get('leg_estimate_s', math.inf))
            if (changed or leg_off) and self.monitor.can_replan(state.t_now):
                if leg_off and 'seg_lengths' in info:
                    self.monitor.learn_leg(state.leg_multiplier, info['seg_lengths'],
                                           info['leg_elapsed_s'], info['leg_estimate_s'])
                return self._replan(state, 'mode:' + assessment.mode if changed else 'slow_leg')
        return None

    def _replan(self, state, reason):
        """Run the scheduler with the talk rule of the current mode; record the result."""
        mode = self.assess(state).mode if self.plan is not None else ON_TRACK
        plan = self.scheduler.plan(state, allow_full=mode in (AHEAD, ON_TRACK))
        self.replans += 1
        self._record(plan, reason, state)
        self.monitor.mode = self.monitor.assess(state, plan, self.scheduler).mode
        return plan


class NaivePolicy(Policy):
    """Visit every reachable stop in file order with core talks (no optimization)."""

    name = 'naive'

    def on_event(self, event, state, info=None):
        """Plan at START and re-route on BLOCKED."""
        if event in (START, BLOCKED):
            seq = self._reachable(list(self.scheduler.building.stops), state)
            talks = {s: 'core' for s in seq}
            plan = self.scheduler.fixed_plan(seq, talks, state)
            if event == BLOCKED:
                self.replans += 1
            return self._record(plan, event.lower(), state)
        return None


POLICIES = {'fixed': FixedPolicy, 'adaptive': AdaptivePolicy, 'naive': NaivePolicy}


def make_policy(name, scheduler, monitor=None):
    """Create a policy by name: 'fixed', 'adaptive' or 'naive'."""
    return POLICIES[name](scheduler, monitor)
