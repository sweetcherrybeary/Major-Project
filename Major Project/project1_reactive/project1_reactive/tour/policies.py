"""
Tour policies (work package A4) -- TO IMPLEMENT.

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

Every policy must keep these attributes up to date, because the simulator and
the tour manager read them: ``plan`` (current TourPlan), ``replans`` (int),
``planning_ms`` (list of each plan's planning_ms), ``last_reason`` (str),
``monitor`` (TimeMonitor). The simulator pops visited items off ``plan.items``.
"""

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

    def assess(self, state):
        """Return the monitor's Assessment of the current plan."""
        return self.monitor.assess(state, self.plan, self.scheduler)


class FixedPolicy(Policy):
    """Plan once; keep the stops and talks; re-route around blocked halls only."""

    name = 'fixed'

    def on_event(self, event, state, info=None):
        """Plan at START; on BLOCKED, re-route to the same remaining stops."""
        raise NotImplementedError('A4: FixedPolicy.on_event')


class AdaptivePolicy(Policy):
    """Replan with the scheduler whenever the monitor or the robot says so."""

    name = 'adaptive'

    def on_event(self, event, state, info=None):
        """Replan on START, ARRIVED, BLOCKED, and on TICKs that show trouble."""
        raise NotImplementedError('A4: AdaptivePolicy.on_event')


class NaivePolicy(Policy):
    """Visit every reachable stop in file order with core talks (no optimization)."""

    name = 'naive'

    def on_event(self, event, state, info=None):
        """Plan at START and re-route on BLOCKED."""
        raise NotImplementedError('A4: NaivePolicy.on_event')


POLICIES = {'fixed': FixedPolicy, 'adaptive': AdaptivePolicy, 'naive': NaivePolicy}


def make_policy(name, scheduler, monitor=None):
    """Create a policy by name: 'fixed', 'adaptive' or 'naive'."""
    return POLICIES[name](scheduler, monitor)
