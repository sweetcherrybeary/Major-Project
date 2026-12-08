"""
Headless tour simulator (work package A5).

Runs a whole tour in 1 tour-second steps without ROS or Gazebo. The robot
follows A* waypoints at the planning speed, stands still for each talk, and
calls ``policy.on_event()`` exactly as the ROS tour manager does.

Disruptions are generated from a seed (D9), so the fixed and the adaptive
policy meet the same disruptions at the same tour times:

* delays   -- short stops while driving (a person in the way): Poisson in time;
* crowds   -- a hall segment slows to 30-70% speed for a time window;
* blockages -- 0-2 hall segments become blocked at random times. The robot does
  not know in advance (D7): it finds out when it drives up to the blockage,
  loses ``stuck_s`` tour seconds (Avoid/Escape, then the stuck report), and
  the policy gets a BLOCKED event.

Hard deadline (D4): value counts only talks finished by T, and the tour is on
time only if the robot is back at the entrance by T. The simulation still runs
to the end so the report can show how late a tour was.
"""

from dataclasses import asdict, dataclass, field
import itertools
import json
import math
import random

from project1_reactive.tour.astar import plan_path, polyline_length, segment_lengths
from project1_reactive.tour.policies import (ARRIVED, BLOCKED, make_policy, START,
                                             TALK_DONE, TICK)
from project1_reactive.tour.scheduler import Scheduler
from project1_reactive.tour.tour_types import TourState

INTENSITY = {
    # delays per tour-minute, crowds per tour, blockage count weights for 0/1/2
    'low': (0.3, 1, (0.5, 0.4, 0.1)),
    'medium': (0.6, 2, (0.2, 0.5, 0.3)),
    'high': (1.0, 3, (0.0, 0.5, 0.5)),
}


@dataclass
class Disruptions:
    """The disruptions of one seeded run, in tour seconds."""

    delays: list = field(default_factory=list)     # [t_start, duration_s]
    crowds: list = field(default_factory=list)     # [segment, t_start, t_end, speed_factor]
    blocks: list = field(default_factory=list)     # [segment, t_appear]

    def to_json(self):
        """Return the disruptions as a JSON string (read by the Gazebo injector)."""
        return json.dumps(asdict(self), indent=1)

    @classmethod
    def from_json(cls, text):
        """Read disruptions written by ``to_json``."""
        return cls(**json.loads(text))


def make_disruptions(seed, building, budget_s, intensity='medium'):
    """Generate the seeded disruptions for one tour of length ``budget_s``."""
    rng = random.Random(f'{seed}-{int(budget_s)}-{intensity}')
    delay_rate, n_crowds, block_weights = INTENSITY[intensity]
    horizon = 1.5 * budget_s
    out = Disruptions()
    t = 0.0
    while True:
        t += rng.expovariate(delay_rate / 60.0)
        if t >= horizon:
            break
        out.delays.append([round(t, 1), round(rng.uniform(2.0, 8.0) * building.time_scale, 1)])
    segments = sorted(building.segments)
    for _ in range(n_crowds):
        seg = rng.choice(segments)
        start = rng.uniform(0.05, 0.7) * budget_s
        out.crowds.append([seg, round(start, 1), round(start + rng.uniform(60.0, 180.0), 1),
                           round(rng.uniform(0.3, 0.7), 2)])
    n_blocks = rng.choices((0, 1, 2), weights=block_weights)[0]
    # Every blockage must leave a detour (D9): never cut the building in two.
    choices = [c for c in itertools.combinations(segments, n_blocks)
               if building.stays_connected(c)]
    for seg in rng.choice(choices):
        out.blocks.append([seg, round(rng.uniform(0.1, 0.6) * budget_s, 1)])
    return out


@dataclass
class RunResult:
    """Summary of one simulated tour (one CSV row) plus its event log."""

    policy: str
    seed: int
    budget_min: float
    on_time: bool
    finish_s: float
    value: float
    planned_value: float
    required_visited: bool
    stops_visited: int
    full_talks: int
    replans: int
    blocks_met: int
    max_planning_ms: float
    mean_planning_ms: float
    events: list = field(default_factory=list)
    intervals: list = field(default_factory=list)

    def row(self):
        """Return the summary fields only (for CSV)."""
        d = asdict(self)
        d.pop('events')
        d.pop('intervals')
        return d


class TourSimulator:
    """Simulate one tour for one policy, budget and disruption set."""

    def __init__(self, building, scheduler=None, tick_s=5.0, stuck_s=30.0,
                 stuck_distance=0.45, dt=1.0):
        """``stuck_s``: tour seconds lost at a blockage before it is reported."""
        self.building = building
        self.scheduler = scheduler if scheduler is not None else Scheduler(building)
        self.tick_s = tick_s
        self.stuck_s = stuck_s
        self.stuck_distance = stuck_distance
        self.dt = dt

    # ------------------------------------------------------------------
    def run(self, policy_name, budget_min, seed, disruptions=None, intensity='medium'):
        """Run one tour and return a RunResult."""
        b = self.building
        budget_s = budget_min * 60.0
        if disruptions is None:
            disruptions = make_disruptions(seed, b, budget_s, intensity)
        policy = make_policy(policy_name, self.scheduler)
        self.policy = policy
        self.dis = disruptions
        self.t = 0.0
        self.x, self.y = b.entrance_xy
        self.state = TourState(t_now=0.0, x=self.x, y=self.y, budget_s=budget_s)
        self.events = []
        self.intervals = []
        self.value = 0.0
        self.full_talks = 0
        self.blocks_met = 0
        self.planned_value = 0.0
        limit = 3.0 * budget_s + 600.0

        plan = policy.on_event(START, self._sync())
        self.planned_value = plan.predicted_value
        self._log('plan', reason='start', plan=plan)
        finish = math.inf
        while self.t < limit:
            item = policy.plan.next_item()
            if item is None:
                break
            arrived = self._drive_to(item.stop_id)
            if not arrived:
                continue                      # replanned mid-leg; take the new first item
            if item.stop_id == 'END':
                finish = self.t
                self._log('finish')
                break
            self._at_stop(item.stop_id)
        stops = b.stops
        required_ok = all(s in self.state.visited for s, st in stops.items() if st.required)
        ms = policy.planning_ms or [0.0]
        return RunResult(
            policy=policy_name, seed=seed, budget_min=budget_min,
            on_time=finish <= budget_s + 1e-6, finish_s=round(finish, 1),
            value=self.value, planned_value=self.planned_value,
            required_visited=required_ok, stops_visited=len(self.state.visited),
            full_talks=self.full_talks, replans=policy.replans, blocks_met=self.blocks_met,
            max_planning_ms=round(max(ms), 2), mean_planning_ms=round(sum(ms) / len(ms), 2),
            events=self.events, intervals=self.intervals)

    # ------------------------------------------------------------------
    def _sync(self, at_stop='', leg_remaining_s=math.nan):
        """Copy the simulator's clock and position into the shared TourState."""
        s = self.state
        s.t_now, s.x, s.y = self.t, self.x, self.y
        s.at_stop = at_stop
        s.leg_remaining_s = leg_remaining_s
        return s

    def _log(self, kind, **detail):
        """Append an event to the log."""
        entry = {'t': round(self.t, 1), 'event': kind}
        plan = detail.pop('plan', None)
        if plan is not None:
            entry['plan'] = [f'{i.stop_id}:{i.talk}' for i in plan.items]
            entry['predicted_finish_s'] = round(plan.predicted_finish_s, 1)
            entry['planning_ms'] = round(plan.planning_ms, 2)
        entry.update(detail)
        self.events.append(entry)

    def _interval(self, kind, t0, t1, stop=''):
        """Record a timeline interval (merging with the previous one of the same kind)."""
        if t1 <= t0:
            return
        if self.intervals and self.intervals[-1][0] == kind and \
                abs(self.intervals[-1][2] - t0) < 1e-6 and self.intervals[-1][3] == stop:
            self.intervals[-1][2] = t1
        else:
            self.intervals.append([kind, t0, t1, stop])

    def _handle_plan(self, plan, reason):
        """Log a new plan if the policy returned one."""
        if plan is not None:
            self._log('plan', reason=reason, plan=plan, mode=self.policy.monitor.mode)

    # ------------------------------------------------------------------
    def _active_blocks(self):
        """Return the segments whose blockage has appeared by now."""
        return {seg for seg, t_appear in self.dis.blocks if self.t >= t_appear}

    def _speed_factor(self):
        """Return the crowd slowdown at the robot's position right now."""
        seg = self.building.segment_at(self.x, self.y)
        factor = 1.0
        for cseg, t0, t1, f in self.dis.crowds:
            if cseg == seg and t0 <= self.t < t1:
                factor = min(factor, f)
        return factor

    def _delayed(self):
        """Return True if a delay event is holding the robot right now."""
        return any(t0 <= self.t < t0 + d for t0, d in self.dis.delays)

    def _block_on_path(self, path, index):
        """Return a newly appeared blocked segment the robot is now stuck at, or None."""
        b = self.building
        known = self.state.blocked
        for seg in self._active_blocks() - known:
            if b.distance_to_block(self.x, self.y, seg) > self.stuck_distance:
                continue
            # Only a blockage on the way ahead stops the robot.
            ahead = path[index:index + 3]
            if any(b.distance_to_block(px, py, seg) < b.inflation for px, py in ahead) or \
                    b.distance_to_block(self.x, self.y, seg) < b.inflation + 0.05:
                return seg
        return None

    def _drive_to(self, target):
        """Drive toward ``target``; return True on arrival, False after a replan."""
        b = self.building
        sched = self.scheduler
        goal = b.entrance_xy if target == 'END' else (b.stops[target].x, b.stops[target].y)
        result = plan_path(b, (self.x, self.y), goal, self.state.blocked)
        if result is None:
            self._log('unreachable', stop=target)
            self.policy.plan.items.pop(0)
            return False
        path, _ = result
        sched.travel.set_position(self.x, self.y, self.state.blocked)
        estimate = sched.travel.time('POS', target, self.state.blocked, self.state.leg_multiplier)
        seglens = segment_lengths(b, path)
        leg_start = self.t
        index = 1
        next_tick = self.t + self.tick_s
        step = b.robot_speed / b.time_scale            # meters per tour second
        while True:
            if index >= len(path):
                self.x, self.y = goal
                self._sync()
                info = {'actual_s': self.t - leg_start, 'estimate_s': estimate,
                        'seg_lengths': seglens}
                if target != 'END':
                    self._handle_plan(self.policy.on_event(ARRIVED, self._sync(at_stop=target),
                                                           info), 'arrived')
                return True
            seg = self._block_on_path(path, index)
            if seg is not None:
                t0 = self.t
                self.t += self.stuck_s
                self._interval('stuck', t0, self.t, target)
                self.state.blocked.add(seg)
                self.blocks_met += 1
                self._log('blocked', segment=seg)
                self._handle_plan(self.policy.on_event(BLOCKED, self._sync()), 'blocked')
                return False
            t0 = self.t
            if self._delayed():
                self._interval('slow', t0, t0 + self.dt, target)
            else:
                factor = self._speed_factor()
                self._interval('drive' if factor >= 1.0 else 'slow', t0, t0 + self.dt, target)
                index = self._advance(path, index, step * factor * self.dt)
            self.t += self.dt
            if self.t >= next_tick:
                next_tick += self.tick_s
                remaining = polyline_length([(self.x, self.y)] + path[index:])
                left_s = remaining * b.seconds_per_meter * self._mean_mult(seglens)
                info = {'leg_elapsed_s': self.t - leg_start, 'leg_estimate_s': estimate,
                        'seg_lengths': seglens}
                plan = self.policy.on_event(TICK, self._sync(leg_remaining_s=left_s), info)
                if plan is not None:
                    self._handle_plan(plan, self.policy.last_reason)
                    return False

    def _mean_mult(self, seglens):
        """Length-weighted learned slowdown over a leg's segments."""
        total = sum(seglens.values()) or 1.0
        mult = self.state.leg_multiplier
        return sum(m * mult.get(s, 1.0) for s, m in seglens.items()) / total

    def _advance(self, path, index, distance):
        """Move up to ``distance`` m along the path; return the index of the next waypoint."""
        while distance > 1e-9 and index < len(path):
            tx, ty = path[index]
            d = math.hypot(tx - self.x, ty - self.y)
            if d <= distance:
                self.x, self.y = tx, ty
                distance -= d
                index += 1
            else:
                self.x += (tx - self.x) * distance / d
                self.y += (ty - self.y) * distance / d
                distance = 0.0
        return index

    def _at_stop(self, stop_id):
        """Give the talk the current plan asks for at this stop (if it still does)."""
        b = self.building
        plan = self.policy.plan
        item = plan.next_item()
        if item is None or item.stop_id != stop_id:
            self._log('skipped', stop=stop_id)
            return
        stop = b.stops[stop_id]
        t0 = self.t
        self.t += stop.talk_s(item.talk)
        self._interval('talk_' + item.talk, t0, self.t, stop_id)
        t1 = self.t
        self.t += b.turn_overhead_s
        self.state.visited.add(stop_id)
        if t1 <= self.state.budget_s + 1e-6:
            self.value += stop.talk_value(item.talk, self.scheduler.full_bonus)
            if item.talk == 'full':
                self.full_talks += 1
        self._log('talk', stop=stop_id, talk=item.talk, end=round(t1, 1))
        plan.items.pop(0)
        self._handle_plan(self.policy.on_event(TALK_DONE, self._sync(at_stop=stop_id)),
                          'talk_done')


def run_one(building, policy_name, budget_min, seed, intensity='medium', scheduler=None):
    """Simulate one tour and return its RunResult."""
    sim = TourSimulator(building, scheduler)
    return sim.run(policy_name, budget_min, seed, intensity=intensity)
