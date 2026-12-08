"""
Tour policies (work package A4).

All policies share one interface, ``on_event(event, state, info)``, used the
same way by the headless simulator and the ROS tour manager. It returns a new
``TourPlan`` when the plan changes, or None to keep the current one.

Events: START, ARRIVED, TALK_DONE, BLOCKED, TICK.

* ``FixedPolicy``    -- plan once at the start; afterwards only re-route around
                        blocked halls to the same stops (D8). No stop or talk changes.
* ``AdaptivePolicy`` -- replan on arrival, on a mode change, when a leg runs
                        clearly long, and when a hall is blocked (D10).
* ``NaivePolicy``    -- every stop in file order with core talks (for testing the robot).
"""

import math

from project1_reactive.tour.time_monitor import TimeMonitor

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

    def _record(self, plan, reason, state):
        """Store a new plan and its bookkeeping."""
        self.plan = plan
        self.planning_ms.append(plan.planning_ms)
        self.last_reason = reason
        self.monitor.last_replan_t = state.t_now
        return plan

    def assess(self, state):
        """Return the monitor's Assessment of the current plan."""
        return self.monitor.assess(state, self.plan, self.scheduler)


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
            seq = [s for s in self._seq if s not in state.visited
                   and not math.isinf(self.scheduler.travel.time(
                       s, 'END', state.blocked))]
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
        """Run the scheduler and record the result."""
        plan = self.scheduler.plan(state)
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
            seq = [s for s in self.scheduler.building.stops if s not in state.visited]
            talks = {s: 'core' for s in seq}
            plan = self.scheduler.fixed_plan(seq, talks, state)
            return self._record(plan, event.lower(), state)
        return None


POLICIES = {'fixed': FixedPolicy, 'adaptive': AdaptivePolicy, 'naive': NaivePolicy}


def make_policy(name, scheduler, monitor=None):
    """Create a policy by name: 'fixed', 'adaptive' or 'naive'."""
    return POLICIES[name](scheduler, monitor)
