"""Tests for the simulation's odometry heading correction (B5)."""

import math

from project1_reactive.geometry import HeadingCorrector
import pytest


def run(corrector, poses):
    """Feed raw odometry poses; return the last corrected pose."""
    out = None
    for pose in poses:
        out = corrector.update(*pose)
    return out


def raw_turn_then_drive(scale, turn_deg, drive_m, start_yaw=0.0):
    """Return raw odometry of a robot that turns in place, then drives straight.

    The odometry over-counts the turn by ``scale``, as the simulator does.
    """
    poses = []
    yaw = start_yaw
    steps = 100
    for _ in range(steps + 1):
        poses.append((0.0, 0.0, yaw))
        yaw += math.radians(turn_deg) * scale / steps
    yaw -= math.radians(turn_deg) * scale / steps
    x = y = 0.0
    for _ in range(steps):
        x += drive_m / steps * math.cos(yaw)
        y += drive_m / steps * math.sin(yaw)
        poses.append((x, y, yaw))
    return poses


def test_scale_one_passes_odometry_through():
    poses = raw_turn_then_drive(1.0, 90.0, 2.0)
    x, y, yaw = run(HeadingCorrector(1.0), poses)
    assert (x, y, yaw) == pytest.approx(poses[-1], abs=1e-9)


def test_measured_case_turn_is_corrected():
    """The undock case: a 172 deg turn that odometry reads as 184 deg."""
    scale = 184.0 / 172.0
    x, y, yaw = run(HeadingCorrector(scale), raw_turn_then_drive(scale, 172.0, 3.0))
    assert math.degrees(yaw) == pytest.approx(172.0, abs=0.1)
    # Driving 3 m after the turn ends where the robot really is.
    assert x == pytest.approx(3.0 * math.cos(math.radians(172.0)), abs=0.01)
    assert y == pytest.approx(3.0 * math.sin(math.radians(172.0)), abs=0.01)


def test_straight_driving_is_unchanged():
    x, y, yaw = run(HeadingCorrector(1.07), raw_turn_then_drive(1.07, 0.0, 2.5))
    assert (x, y, yaw) == pytest.approx((2.5, 0.0, 0.0), abs=1e-9)


def test_reversing_keeps_its_sign():
    """Backing up (the undock) moves backward along the corrected heading."""
    corrector = HeadingCorrector(1.07)
    corrector.update(0.0, 0.0, 0.0)
    x, y, _ = corrector.update(-0.3, 0.0, 0.0)
    assert (x, y) == pytest.approx((-0.3, 0.0))
