#!/usr/bin/env python3
"""
Headless hall-width check for the tour building (B1, step 5).

Before driving the building in Gazebo, this script asks the question the
width test is about: would Escape or Avoid fire while the robot drives down
the middle of a hall, turns at a junction, or stands at a stop?

It ray-casts a simulated 360-degree lidar scan against the walls in
building.yaml and feeds it to the real ``ObstacleDetector`` from
perception.py with the parameters in config/params.yaml, so it uses exactly
the thresholds the controller uses. Poses tested:

* every hall centerline, both directions, every 0.1 m, also off-center by
  up to ``--offset`` m and turned up to ``--heading-error`` degrees;
* every junction, at 16 headings (turning in place);
* every stop, at its talk heading.

Usage (from the package folder):

    python3 tools/check_widths.py
    python3 tools/check_widths.py --offset 0.2 --heading-error 20

Exit status 0 means no false trigger. Gazebo is still the final word: the
real robot body, the dock and lidar noise are not modeled here.
"""

import argparse
import math
from pathlib import Path
import sys

PACKAGE_DIR = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(PACKAGE_DIR))

from project1_reactive.geometry import LidarMount  # noqa: E402
from project1_reactive.perception import ObstacleDetector  # noqa: E402
import yaml  # noqa: E402

DEFAULT_BUILDING = PACKAGE_DIR / 'config' / 'building.yaml'
DEFAULT_PARAMS = PACKAGE_DIR / 'config' / 'params.yaml'
BEAMS = 720                     # 0.5 degree spacing
RANGE_MAX = 12.0


def ray_rect_distance(ox, oy, dx, dy, rect):
    """
    Return the distance along a ray to an axis-aligned rectangle, or inf.

    Slab method. A ray starting inside the rectangle returns 0.
    """
    t_near, t_far = 0.0, math.inf
    for origin, direction, low, high in ((ox, dx, rect[0], rect[2]),
                                         (oy, dy, rect[1], rect[3])):
        if abs(direction) < 1e-12:
            if origin < low or origin > high:
                return math.inf
            continue
        t1 = (low - origin) / direction
        t2 = (high - origin) / direction
        if t1 > t2:
            t1, t2 = t2, t1
        t_near = max(t_near, t1)
        t_far = min(t_far, t2)
        if t_near > t_far:
            return math.inf
    return t_near


def simulate_scan(x, y, yaw, rects, mount):
    """Return (angle_min, angle_increment, ranges) for a lidar at robot pose (x, y, yaw)."""
    lx, ly, lyaw = mount.sensor_pose_in_world(x, y, yaw)
    increment = 2.0 * math.pi / BEAMS
    angle_min = -math.pi
    ranges = []
    for i in range(BEAMS):
        angle = lyaw + angle_min + i * increment
        dx, dy = math.cos(angle), math.sin(angle)
        hit = min(ray_rect_distance(lx, ly, dx, dy, r) for r in rects)
        ranges.append(hit if hit <= RANGE_MAX else math.inf)
    return angle_min, increment, ranges


def load_detector(params_path):
    """Build an ObstacleDetector with the reactive controller's parameters."""
    params = {}
    if Path(params_path).exists():
        with open(params_path, 'r', encoding='utf-8') as handle:
            data = yaml.safe_load(handle) or {}
        # params.yaml uses 'reactive_controller'; robot_params.yaml uses the
        # namespace wildcard '/**/reactive_controller'.
        node = data.get('reactive_controller') or data.get('/**/reactive_controller') or {}
        params = node.get('ros__parameters', {})
    mount = LidarMount(params.get('lidar_x_offset', -0.04),
                       params.get('lidar_y_offset', 0.0),
                       math.radians(params.get('lidar_yaw_offset_deg', 90.0)))
    detector = ObstacleDetector(
        mount,
        robot_radius=params.get('robot_radius', 0.17),
        front_half_angle=math.radians(params.get('front_half_angle_deg', 60.0)),
        center_band=math.radians(params.get('center_band_deg', 5.0)),
        threshold=params.get('obstacle_distance', 0.3048),
        symmetry_tolerance=params.get('symmetry_tolerance', 0.05),
        self_filter_margin=params.get('self_filter_margin', 0.0),
        outlier_beams=params.get('outlier_beams', 0))
    return mount, detector


def nearest_clearance(pose, rects, mount, detector):
    """Return the smaller front clearance (m) the detector sees at a pose."""
    angle_min, increment, ranges = simulate_scan(*pose, rects, mount)
    return detector.detect(angle_min, increment, ranges, 0.05, RANGE_MAX).nearest()


def test_poses(building, offset, heading_error_deg):
    """
    Yield (label, (x, y, yaw)) for every pose to test.

    Hall poses stop 0.8 m short of each junction so that the dead-end wall
    beyond a corner (which the robot turns away from) is not counted.
    """
    junctions = building.get('junctions', {})
    err = math.radians(heading_error_deg)
    for seg in building.get('segments', []):
        ax, ay = junctions[seg['from']]
        bx, by = junctions[seg['to']]
        length = math.hypot(bx - ax, by - ay)
        ux, uy = (bx - ax) / length, (by - ay) / length
        steps = int(length / 0.1)
        for direction in (1, -1):
            base_yaw = math.atan2(uy * direction, ux * direction)
            for k in range(steps + 1):
                s = k * 0.1
                if s < 0.0 or length - s < 0.0:
                    continue
                along_to_end = (length - s) if direction == 1 else s
                if along_to_end < 0.8:
                    continue
                cx, cy = ax + ux * s, ay + uy * s
                for lateral in (-offset, 0.0, offset):
                    for d_yaw in (-err, 0.0, err):
                        x = cx - uy * lateral
                        y = cy + ux * lateral
                        yield (f'hall {seg["id"]}', (x, y, base_yaw + d_yaw))
    for name, (x, y) in junctions.items():
        for k in range(16):
            yield (f'junction {name}', (x, y, k * math.pi / 8.0))
    for stop in building['stops']:
        yield (f'stop {stop["id"]}', (stop['x'], stop['y'], stop['yaw']))


def run_check(building, mount, detector, offset=0.15, heading_error_deg=15.0):
    """
    Return {label: (worst clearance, number of triggering poses, number of poses)}.

    A pose "triggers" when the nearest front clearance is within the
    obstacle threshold, i.e. when Avoid or Escape would take control.
    """
    rects = [wall['rect'] for wall in building['walls']]
    results = {}
    for label, pose in test_poses(building, offset, heading_error_deg):
        clearance = nearest_clearance(pose, rects, mount, detector)
        worst, bad, total = results.get(label, (math.inf, 0, 0))
        results[label] = (min(worst, clearance),
                          bad + (1 if detector.is_near(clearance) else 0),
                          total + 1)
    return results


def main(argv=None):
    """Command-line entry point."""
    parser = argparse.ArgumentParser(description='Lidar hall-width check.')
    parser.add_argument('--building', default=str(DEFAULT_BUILDING))
    parser.add_argument('--params', default=str(DEFAULT_PARAMS))
    parser.add_argument('--offset', type=float, default=0.15,
                        help='lateral offset from the centerline to test (m)')
    parser.add_argument('--heading-error', type=float, default=15.0,
                        help='heading error to test (degrees)')
    args = parser.parse_args(argv)

    with open(args.building, 'r', encoding='utf-8') as handle:
        building = yaml.safe_load(handle)
    mount, detector = load_detector(args.params)
    results = run_check(building, mount, detector, args.offset, args.heading_error)

    print(f'threshold {detector.threshold:.3f} m from the body, '
          f'front arc +/-{math.degrees(detector.front_half_angle):.0f} deg, '
          f'offset {args.offset} m, heading error {args.heading_error} deg')
    failures = 0
    for label in sorted(results):
        worst, bad, total = results[label]
        status = 'OK ' if bad == 0 else 'FAIL'
        failures += bad
        print(f'  {status} {label:14s} worst clearance {worst:5.2f} m '
              f'({bad}/{total} poses trigger)')
    print('no false triggers' if failures == 0 else f'{failures} triggering poses')
    return 0 if failures == 0 else 1


if __name__ == '__main__':
    sys.exit(main())
