"""Tests for tools/check_calibration.py (B5 step 1)."""

import importlib.util
import json
from pathlib import Path

import pytest

TOOL = Path(__file__).resolve().parent.parent / 'tools' / 'check_calibration.py'
spec = importlib.util.spec_from_file_location('check_calibration', TOOL)
calibration = importlib.util.module_from_spec(spec)
spec.loader.exec_module(calibration)


def make_events():
    """Return a small tour log: three clean legs and one cut short by a replan."""
    return [
        {'event': 'plan', 'reason': 'start', 'predicted_finish_s': 600.0},
        {'event': 'go', 'stop': 'S7', 'estimate_s': 40.0},
        {'event': 'arrived', 'stop': 'S7', 'actual_s': 50.0},
        {'event': 'go', 'stop': 'S3', 'estimate_s': 100.0},
        {'event': 'plan', 'reason': 'slow_leg'},
        {'event': 'go', 'stop': 'S3', 'estimate_s': 60.0},     # replan: new leg, same stop
        {'event': 'arrived', 'stop': 'S3', 'actual_s': 70.0},
        {'event': 'go', 'stop': 'S2', 'estimate_s': 80.0},
        {'event': 'arrived', 'stop': 'S2', 'actual_s': 90.0},
    ]


def test_legs_pair_each_arrival_with_its_latest_go():
    """The leg cut short by a replan is skipped; its replacement counts."""
    legs = calibration.completed_legs(make_events())
    assert legs == [('S7', 40.0, 50.0), ('S3', 60.0, 70.0), ('S2', 80.0, 90.0)]


def test_fit_recovers_speed_ratio_and_overhead():
    """Legs taking 1.25 x planned + 6 s give a = 1.25, b = 6."""
    legs = [('S1', p, 1.25 * p + 6.0) for p in (30.0, 60.0, 90.0, 150.0)]
    a, b = calibration.fit_line(legs)
    assert a == pytest.approx(1.25)
    assert b == pytest.approx(6.0)


def test_command_line_prints_a_suggestion(tmp_path, capsys):
    """The tool reads a log and suggests a slower speed for a slow robot."""
    log = tmp_path / 'adaptive_30min_seed101_test.json'
    row = {'policy': 'adaptive', 'budget_min': 30.0, 'blocks_met': 0, 'finish_s': 660.0}
    log.write_text(json.dumps({'row': row, 'events': make_events()}), encoding='utf-8')
    assert calibration.main([str(log)]) == 0
    out = capsys.readouterr().out
    assert 'predicted finish 600 s, actual 660 s: +10.0 %' in out
    assert 'robot_speed_mps:' in out
