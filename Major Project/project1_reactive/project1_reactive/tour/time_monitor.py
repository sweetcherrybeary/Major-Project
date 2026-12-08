"""
Time monitor (work package A4) -- TO IMPLEMENT.

Slack = T - (now + estimated time to finish the current plan). The mode says
what the scheduler can still fit (decision D6):

* ``ahead``    -- slack >= +10% of the time left: room to extend or add.
* ``on_track`` -- slack between -5% and +10%: keep the plan.
* ``behind``   -- slack below -5%, but the plan with core talks only still fits.
* ``critical`` -- even core talks only do not fit: optional stops must go.

Also from the plan (A4, D10): hysteresis (a new mode must hold for 2 checks),
at most one replan per 5 tour seconds, a 'leg is off' test (10% and 20 s over
the estimate), and leg-time learning (exponential average, alpha = 0.5,
decaying back toward 1 with a 120 tour-second time constant).

Keep the names and signatures below: policies.py and the tests call them.
"""

from dataclasses import dataclass

AHEAD = 'ahead'
ON_TRACK = 'on_track'
BEHIND = 'behind'
CRITICAL = 'critical'
MODES = (AHEAD, ON_TRACK, BEHIND, CRITICAL)


@dataclass
class Assessment:
    """The monitor's view of one moment of the tour."""

    mode: str
    slack_s: float
    finish_s: float          # estimated finish on the tour clock
    core_finish_s: float     # estimated finish with core talks only


class TimeMonitor:
    """Classify slack into modes, decide on replans and learn leg times."""

    def __init__(self, ahead_frac=0.10, behind_frac=0.05, hold_checks=2,
                 min_replan_gap_s=5.0, leg_off_frac=0.10, leg_off_s=20.0,
                 alpha=0.5, tau_s=120.0, min_mult=0.5, max_mult=4.0):
        """Store the thresholds (fractions of the time left, tour seconds)."""
        self.ahead_frac = ahead_frac
        self.behind_frac = behind_frac
        self.hold_checks = hold_checks
        self.min_replan_gap_s = min_replan_gap_s
        self.leg_off_frac = leg_off_frac
        self.leg_off_s = leg_off_s
        self.alpha = alpha
        self.tau_s = tau_s
        self.min_mult = min_mult
        self.max_mult = max_mult
        self.mode = ON_TRACK
        self.last_replan_t = -float('inf')

    def assess(self, state, plan, scheduler):
        """Return the Assessment for ``plan`` at ``state`` (uses scheduler.remaining_time)."""
        raise NotImplementedError('A4: assess')

    def mode_changed(self, assessment):
        """Return True once a new mode has held for ``hold_checks`` checks; update self.mode."""
        raise NotImplementedError('A4: mode_changed')

    def can_replan(self, t_now):
        """Return True if at least ``min_replan_gap_s`` passed since ``last_replan_t``."""
        raise NotImplementedError('A4: can_replan')

    def leg_is_off(self, elapsed_s, estimate_s):
        """Return True if the current leg runs clearly longer than planned."""
        raise NotImplementedError('A4: leg_is_off')

    def decay(self, multipliers, t_now):
        """Let learned slowdowns in ``multipliers`` fade back toward 1 (in place)."""
        raise NotImplementedError('A4: decay')

    def learn_leg(self, multipliers, seg_lengths, actual_s, estimate_s):
        """Blend actual / estimate into the crossed segments' multipliers (in place)."""
        raise NotImplementedError('A4: learn_leg')
