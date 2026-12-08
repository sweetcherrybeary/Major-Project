"""
Time monitor (work package A4).

Slack = T - (now + estimated time to finish the current plan). The mode says
what the scheduler can still fit (decision D6):

* ``ahead``    -- slack >= +10% of the time left: room to extend or add.
* ``on_track`` -- slack between -5% and +10%: keep the plan.
* ``behind``   -- slack below -5%, but the plan with core talks only still fits.
* ``critical`` -- even core talks only do not fit: optional stops must go.

"Behind" versus "critical" is decided by asking the scheduler how long the
current plan would take with core talks only (``remaining_time(core_only)``).

Replan control (D10): a new mode must hold for ``hold_checks`` consecutive
checks before it counts (hysteresis), monitor-triggered replans are at least
``min_replan_gap_s`` tour seconds apart, and a leg is "off" when it runs both
10% and 20 s over its estimate.

Leg learning (A4 step 4): after a leg, the hall segments it crossed get the
ratio actual / estimated time, blended in with weight ``alpha`` (0.5), and
every learned slowdown decays back toward 1 with time constant ``tau_s``
(120 tour seconds). Ratios are clamped to [min_mult, max_mult].
"""

from dataclasses import dataclass
import math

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
        self._candidate = None
        self._candidate_count = 0
        self._last_decay_t = None
        self.last_replan_t = -math.inf

    def classify(self, slack_s, remaining_s, core_finish_s, budget_s):
        """Return the mode for a slack, the time left and the core-only finish (D6)."""
        left = max(remaining_s, 60.0)            # avoid tiny denominators near the end
        if core_finish_s > budget_s + 1e-6:
            return CRITICAL
        if slack_s >= self.ahead_frac * left:
            return AHEAD
        if slack_s >= -self.behind_frac * left:
            return ON_TRACK
        return BEHIND

    def assess(self, state, plan, scheduler):
        """Return the Assessment for ``plan`` at ``state`` (uses scheduler.remaining_time)."""
        finish = state.t_now + scheduler.remaining_time(plan, state)
        core_finish = state.t_now + scheduler.remaining_time(plan, state, core_only=True)
        slack = state.budget_s - finish
        mode = self.classify(slack, state.remaining_s, core_finish, state.budget_s)
        return Assessment(mode, slack, finish, core_finish)

    def mode_changed(self, assessment):
        """Return True once a new mode has held for ``hold_checks`` checks; update self.mode."""
        if assessment.mode == self.mode:
            self._candidate = None
            self._candidate_count = 0
            return False
        if assessment.mode == self._candidate:
            self._candidate_count += 1
        else:
            self._candidate = assessment.mode
            self._candidate_count = 1
        if self._candidate_count >= self.hold_checks:
            self.mode = assessment.mode
            self._candidate = None
            self._candidate_count = 0
            return True
        return False

    def can_replan(self, t_now):
        """Return True if at least ``min_replan_gap_s`` passed since ``last_replan_t``."""
        return t_now - self.last_replan_t >= self.min_replan_gap_s

    def leg_is_off(self, elapsed_s, estimate_s):
        """Return True if the current leg runs clearly longer than planned (10% and 20 s)."""
        if not math.isfinite(estimate_s):
            return False
        limit = estimate_s * (1.0 + self.leg_off_frac)
        return elapsed_s > limit and elapsed_s > estimate_s + self.leg_off_s

    def decay(self, multipliers, t_now):
        """Let learned slowdowns in ``multipliers`` fade back toward 1 (in place)."""
        if self._last_decay_t is None:
            self._last_decay_t = t_now
            return
        dt = max(t_now - self._last_decay_t, 0.0)
        self._last_decay_t = t_now
        if dt <= 0.0:
            return
        k = math.exp(-dt / self.tau_s)
        for seg in list(multipliers):
            multipliers[seg] = 1.0 + (multipliers[seg] - 1.0) * k

    def learn_leg(self, multipliers, seg_lengths, actual_s, estimate_s):
        """Blend actual / estimate into the crossed segments' multipliers (in place)."""
        if estimate_s <= 1.0 or not seg_lengths or not math.isfinite(estimate_s):
            return
        ratio = min(max(actual_s / estimate_s, self.min_mult), self.max_mult)
        for seg in seg_lengths:
            if seg is None:
                continue
            old = multipliers.get(seg, 1.0)
            multipliers[seg] = (1.0 - self.alpha) * old + self.alpha * ratio
