"""Tests for FollowPathBehavior and MapFrame (work package B2), without a simulator."""

import math
import random

from project1_reactive.arbiter import PriorityArbiter
from project1_reactive.behaviors import build_behaviors, FollowPathBehavior, SensorState
from project1_reactive.geometry import LidarMount, MapFrame
from project1_reactive.perception import FrontObstacles
import pytest


def make_robot(x=0.0, y=0.0, yaw=0.0):
    """Return (arbiter, follow, state) with open space all around."""
    behaviors, _ = build_behaviors({'mount': LidarMount(0.0, 0.0, math.pi / 2.0)},
                                   random.Random(0))
    follow = next(b for b in behaviors if b.name == 'follow_path')
    state = SensorState(now=100.0, scan_time=100.0)
    state.pose.update_from_odom(x, y, yaw, 100.0)
    return PriorityArbiter(behaviors), follow, state


def drive(arbiter, follow, state, seconds, dt=0.05, obstacles=None):
    """Integrate a unicycle robot under the arbiter's commands; return the winners seen."""
    winners = set()
    for _ in range(int(seconds / dt)):
        state.now += dt
        state.scan_time = state.now
        state.obstacles = obstacles() if obstacles else FrontObstacles()
        winner, cmd = arbiter.step(state)
        follow.observe(winner, state.now)
        winners.add(winner)
        p = state.pose
        yaw = p.yaw + cmd.angular * dt
        state.pose.update_from_odom(p.x + cmd.linear * dt * math.cos(yaw),
                                    p.y + cmd.linear * dt * math.sin(yaw), yaw, state.now)
        if follow.status in ('arrived', 'stuck') and winner != 'follow_path':
            break
    return winners


def test_no_path_means_old_behavior():
    """Without a path FollowPath passes and the robot wanders as before."""
    arbiter, follow, state = make_robot()
    assert follow.status == 'idle'
    assert arbiter.step(state)[0] == 'drive_forward'


def test_straight_line_reaches_goal_and_holds():
    """A straight path is followed to the goal, then the robot stands still."""
    arbiter, follow, state = make_robot()
    follow.set_path([(1.0, 0.0), (2.0, 0.0)])
    drive(arbiter, follow, state, 20.0)
    assert follow.status == 'arrived'
    assert math.hypot(state.pose.x - 2.0, state.pose.y) < 0.3
    winner, cmd = arbiter.step(state)
    assert winner == 'follow_path'
    assert cmd.linear == 0.0 and cmd.angular == 0.0


def test_corner_and_final_heading():
    """A 90-degree corner is taken, and the robot turns to the talk heading."""
    arbiter, follow, state = make_robot()
    follow.set_path([(1.0, 0.0), (1.0, 1.0)], final_yaw=math.pi)
    drive(arbiter, follow, state, 30.0)
    for _ in range(100):
        state.now += 0.05
        _, cmd = arbiter.step(state)
        yaw = state.pose.yaw + cmd.angular * 0.05
        state.pose.update_from_odom(state.pose.x, state.pose.y, yaw, state.now)
    assert follow.status == 'arrived'
    assert math.hypot(state.pose.x - 1.0, state.pose.y - 1.0) < 0.3
    assert abs(math.remainder(state.pose.yaw - math.pi, 2 * math.pi)) < math.radians(12)


def test_turns_in_place_when_facing_away():
    """A goal behind the robot starts with a turn in place."""
    arbiter, follow, state = make_robot(yaw=math.pi)
    follow.set_path([(2.0, 0.0)])
    winner, cmd = arbiter.step(state)
    assert winner == 'follow_path'
    assert cmd.linear == 0.0 and abs(cmd.angular) > 0.0


def test_avoid_still_outranks_follow_path():
    """An asymmetric obstacle within 1 ft makes Avoid take over."""
    arbiter, follow, state = make_robot()
    follow.set_path([(2.0, 0.0)])
    state.obstacles = FrontObstacles(left=0.2, right=math.inf)
    assert arbiter.step(state)[0] == 'avoid'


def test_blocked_path_reports_stuck():
    """A wall the robot keeps avoiding makes FollowPath report stuck."""
    arbiter, follow, state = make_robot()
    follow.set_path([(3.0, 0.0)])

    def wall():
        return FrontObstacles(left=0.2, right=0.4) if state.pose.x > 0.5 else FrontObstacles()

    drive(arbiter, follow, state, 40.0, obstacles=wall)
    assert follow.status == 'stuck'
    assert not follow.path


def test_no_progress_reports_stuck():
    """Being held in place (e.g. a bumper halt) ends in stuck after the timeout."""
    follow = FollowPathBehavior(stuck_time=2.0)
    state = SensorState(now=0.0, scan_time=0.0)
    follow.set_path([(5.0, 0.0)])
    for k in range(80):
        state.now = k * 0.05
        follow.update(state)
    assert follow.status == 'stuck'


def test_map_frame_round_trip():
    """Odometry and building coordinates convert back and forth."""
    frame = MapFrame(1.0, 0.85, math.pi / 2.0)
    bx, by, byaw = frame.to_map(1.0, 0.0, 0.0)
    assert (bx, by) == pytest.approx((1.0, 1.85))
    assert byaw == pytest.approx(math.pi / 2.0)
    ox, oy, _ = frame.to_odom(bx, by, byaw)
    assert (ox, oy) == pytest.approx((1.0, 0.0))


def test_map_frame_reference():
    """set_reference maps the given odometry pose exactly onto the start pose."""
    frame = MapFrame()
    frame.set_reference(3.2, -1.0, 0.7, 1.0, 0.85, 0.0)
    x, y, yaw = frame.to_map(3.2, -1.0, 0.7)
    assert (x, y) == pytest.approx((1.0, 0.85))
    assert yaw == pytest.approx(0.0, abs=1e-9)
