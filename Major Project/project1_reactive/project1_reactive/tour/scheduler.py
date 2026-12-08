"""
Orienteering scheduler (work package A3).

Choose which stops to visit, in what order and with which talk version, to
maximize tour value within the time left (D2):

    maximize   sum(value of stops with a finished core talk)
               + full_bonus * sum(value of stops given the full talk)
    subject to travel + talks + per-stop overhead + reserve <= time left

Steps, run from any tour state so the same code serves replanning:

1. Required stops: cheapest insertion between the robot and the end, then 2-opt.
2. Optional stops: insert the stop with the best value per extra minute at its
   cheapest position while the plan still fits.
3. 2-opt over the whole sequence, then try step 2 once more.
4. Swap: replace one chosen optional stop with an unchosen one (refilling any
   time this frees) when that raises the value and still fits. This fixes
   the main weakness of the value-per-minute rule, which can fill the time
   with cheap stops and leave no room for a better one.
5. Talk extension: switch chosen stops from core to full, best bonus per extra
   minute first, while time remains.

Ties are broken by stop id so the same input always gives the same plan.
"""

import math
import time

from project1_reactive.tour.astar import TravelModel
from project1_reactive.tour.tour_types import PlanItem, TourPlan

END = TravelModel.END
POS = TravelModel.POS


class Scheduler:
    """Plan tours over a building with a shared travel-time model."""

    def __init__(self, building, travel=None, full_bonus=0.5, allow_full=True):
        """``full_bonus``: extra value for a full talk, as a fraction of the stop's value."""
        self.building = building
        self.travel = travel if travel is not None else TravelModel(building)
        self.full_bonus = full_bonus
        self.allow_full = allow_full
        self.overhead = building.turn_overhead_s

    # ------------------------------------------------------------------
    # Costs
    # ------------------------------------------------------------------
    def _t(self, a, b, state):
        """Travel time between two named points for this state."""
        return self.travel.time(a, b, state.blocked, state.leg_multiplier)

    def route_time(self, seq, state, start=POS):
        """Return the travel time of start -> seq... -> END."""
        total = 0.0
        prev = start
        for sid in seq:
            total += self._t(prev, sid, state)
            prev = sid
        return total + self._t(prev, END, state)

    def plan_time(self, seq, talks, state, start=POS):
        """Return travel + talks + overhead for a sequence and its talk versions."""
        stops = self.building.stops
        talk_time = sum(stops[s].talk_s(talks.get(s, 'core')) + self.overhead for s in seq)
        return self.route_time(seq, state, start) + talk_time

    def _insert_cost(self, seq, sid, pos, state, start):
        """Extra travel from putting ``sid`` at index ``pos`` of ``seq``."""
        prev = seq[pos - 1] if pos > 0 else start
        nxt = seq[pos] if pos < len(seq) else END
        return (self._t(prev, sid, state) + self._t(sid, nxt, state)
                - self._t(prev, nxt, state))

    def _best_position(self, seq, sid, state, start):
        """Return (extra travel, index) of the cheapest place to insert ``sid``."""
        best = (math.inf, 0)
        for pos in range(len(seq) + 1):
            cost = self._insert_cost(seq, sid, pos, state, start)
            if cost < best[0] - 1e-9:
                best = (cost, pos)
        return best

    def two_opt(self, seq, state, start=POS):
        """Improve the order by reversing sub-sequences while travel time drops."""
        seq = list(seq)
        improved = True
        while improved and len(seq) >= 2:
            improved = False
            best = self.route_time(seq, state, start)
            for i in range(len(seq) - 1):
                for j in range(i + 1, len(seq)):
                    cand = seq[:i] + seq[i:j + 1][::-1] + seq[j + 1:]
                    t = self.route_time(cand, state, start)
                    if t < best - 1e-6:
                        seq, best, improved = cand, t, True
        return seq

    # ------------------------------------------------------------------
    # Planning
    # ------------------------------------------------------------------
    def candidates(self, state):
        """Return the stops still to visit that can be reached, sorted by id."""
        out = []
        for sid in sorted(self.building.stops, key=_stop_key):
            if sid in state.visited:
                continue
            if math.isinf(self._t(POS, sid, state)) or math.isinf(self._t(sid, END, state)):
                continue
            out.append(sid)
        return out

    def plan(self, state, allow_full=None, reserve_s=None):
        """Return the best ``TourPlan`` found from ``state``."""
        t0 = time.perf_counter()
        allow_full = self.allow_full if allow_full is None else allow_full
        self.travel.set_position(state.x, state.y, state.blocked)
        stops = self.building.stops
        if reserve_s is None:
            reserve_s = self.building.reserve_fraction * state.budget_s
        available = state.remaining_s - reserve_s
        cands = self.candidates(state)
        required = [s for s in cands if stops[s].required]
        optional = [s for s in cands if not stops[s].required]

        # 1. Required stops, cheapest insertion then 2-opt.
        seq = []
        for sid in required:
            _, pos = self._best_position(seq, sid, state, POS)
            seq.insert(pos, sid)
        seq = self.two_opt(seq, state)
        talks = {s: 'core' for s in seq}
        feasible = self.plan_time(seq, talks, state) <= available + 1e-6

        # 2-3. Optional stops by value per extra time, then 2-opt and retry.
        seq = self._insert_optional(seq, optional, talks, state, available)
        seq = self.two_opt(seq, state)
        seq = self._insert_optional(seq, optional, talks, state, available)

        # 4. Swap optional stops while that raises the value.
        if feasible:
            seq = self._swap_optional(seq, optional, talks, state, available)

        # 5. Talk extension.
        if allow_full:
            self._extend_talks(seq, talks, state, available)

        plan = self._make_plan(seq, talks, state, feasible)
        plan.planning_ms = (time.perf_counter() - t0) * 1000.0
        return plan

    def _insert_optional(self, seq, optional, talks, state, available):
        """Greedily insert optional stops while the plan fits."""
        stops = self.building.stops
        seq = list(seq)
        while True:
            used = self.plan_time(seq, talks, state)
            best = None
            for sid in optional:
                if sid in seq:
                    continue
                extra, pos = self._best_position(seq, sid, state, POS)
                dt = extra + stops[sid].core_talk_s + self.overhead
                if used + dt > available + 1e-6:
                    continue
                ratio = stops[sid].value / max(dt, 1e-6)
                if best is None or ratio > best[0] + 1e-12:
                    best = (ratio, sid, pos)
            if best is None:
                return seq
            _, sid, pos = best
            seq.insert(pos, sid)
            talks[sid] = 'core'

    def _core_value(self, seq):
        """Return the value of a sequence with core talks."""
        return sum(self.building.stops[s].value for s in seq)

    def _swap_optional(self, seq, optional, talks, state, available, max_rounds=20):
        """
        Replace one chosen optional stop with an unchosen one while value rises.

        Each candidate swap removes stop ``out``, inserts stop ``new`` at its
        cheapest position, runs 2-opt and refills free time with the greedy
        insertion. The best improving swap is kept; repeat until none helps.
        Every try is checked against the time available, so the plan still fits.
        """
        stops = self.building.stops
        seq = list(seq)
        for _ in range(max_rounds):
            value = self._core_value(seq)
            best = None
            chosen = [s for s in seq if not stops[s].required]
            unchosen = [s for s in optional if s not in seq]
            for out in chosen:
                base = [s for s in seq if s != out]
                for new in unchosen:
                    _, pos = self._best_position(base, new, state, POS)
                    cand = self.two_opt(base[:pos] + [new] + base[pos:], state)
                    trial_talks = {s: 'core' for s in cand}
                    if self.plan_time(cand, trial_talks, state) > available + 1e-6:
                        continue
                    cand = self._insert_optional(cand, optional, trial_talks, state,
                                                 available)
                    gain = self._core_value(cand) - value
                    if gain > 1e-9 and (best is None or gain > best[0] + 1e-9):
                        best = (gain, cand)
            if best is None:
                break
            seq = best[1]
        for sid in seq:
            talks.setdefault(sid, 'core')
        for sid in list(talks):
            if sid not in seq:
                del talks[sid]
        return seq

    def _extend_talks(self, seq, talks, state, available):
        """Upgrade core talks to full talks, best bonus per extra second first."""
        stops = self.building.stops
        used = self.plan_time(seq, talks, state)
        order = sorted(
            (s for s in seq if talks.get(s) == 'core'),
            key=lambda s: (-(self.full_bonus * stops[s].value)
                           / max(stops[s].full_talk_s - stops[s].core_talk_s, 1e-6),
                           _stop_key(s)))
        for sid in order:
            extra = stops[sid].full_talk_s - stops[sid].core_talk_s
            if used + extra <= available + 1e-6:
                talks[sid] = 'full'
                used += extra

    def _make_plan(self, seq, talks, state, feasible):
        """Fill in ETAs, the predicted value and the predicted finish time."""
        stops = self.building.stops
        items = []
        t = state.t_now
        prev = POS
        value = 0.0
        for sid in seq:
            leg = self._t(prev, sid, state)
            t += leg
            items.append(PlanItem(stop_id=sid, talk=talks.get(sid, 'core'), eta_s=t,
                                  travel_s=leg))
            t += stops[sid].talk_s(talks.get(sid, 'core')) + self.overhead
            value += stops[sid].talk_value(talks.get(sid, 'core'), self.full_bonus)
            prev = sid
        leg = self._t(prev, END, state)
        t += leg
        items.append(PlanItem(stop_id=END, talk='none', eta_s=t, travel_s=leg))
        return TourPlan(items=items, predicted_value=value, predicted_finish_s=t,
                        feasible=feasible and t <= state.budget_s + 1e-6)

    def fixed_plan(self, seq, talks, state):
        """Return a plan that keeps a given order and talks (used by the fixed policy)."""
        self.travel.set_position(state.x, state.y, state.blocked)
        seq = [s for s in seq if s not in state.visited]
        plan = self._make_plan(seq, talks, state, True)
        return plan

    def remaining_time(self, plan, state, core_only=False):
        """Estimate the time from now to the end of ``plan``, optionally with core talks only."""
        stops = self.building.stops
        if not plan.items:
            return 0.0
        first = plan.items[0]
        leg = state.leg_remaining_s
        if math.isnan(leg):
            self.travel.set_position(state.x, state.y, state.blocked)
            leg = self._t(POS, first.stop_id, state)
        total = leg
        prev = first.stop_id
        for item in plan.items:
            if item is not first:
                total += self._t(prev, item.stop_id, state)
                prev = item.stop_id
            if item.talk != 'none':
                talk = 'core' if core_only else item.talk
                total += stops[item.stop_id].talk_s(talk) + self.overhead
        return total


def _stop_key(sid):
    """Sort stop ids naturally (S2 before S10)."""
    digits = ''.join(ch for ch in sid if ch.isdigit())
    return (sid.rstrip('0123456789'), int(digits) if digits else 0, sid)
