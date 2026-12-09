#!/usr/bin/env python3
"""
Compare the robot's odometry with Gazebo's true pose (B5 debugging).

The tour manager knows where the robot is only through odometry (/odom)
plus the spawn pose. If odometry drifts, every path goes to the wrong place.
This script prints, every 2 s, where odometry says the robot is (in building
coordinates) next to where Gazebo says it really is, and the difference:

    python3 tools/check_odom_drift.py               # spawn pose from config/building.yaml
    python3 tools/check_odom_drift.py --spawn 0.55 0.85 3.1416
    python3 tools/check_odom_drift.py --odom-topic odom_corrected   # check the correction

It also sums how far odometry and the truth turned between reports (only
while the robot turns by more than 3 deg in 2 s) and prints the ratio: that is
the yaw_scale for config/params.yaml (odom_corrector). Measured on /odom it is
the value itself; measured on /odom_corrected it should be close to 1.0, and
the new value is the current yaw_scale times the printed ratio.

The true pose comes from Gazebo's /world/<world>/pose/info topic (published
by the world's scene broadcaster, with or without the Gazebo window), read
with ``gz topic -e -n 1`` every 2 s. (A ros_gz bridge would drop the entity
names, so the robot could not be told apart from its links.)

Run it while the simulation is running (Gazebo window or not). A heading
error that keeps growing, or jumps when the robot bumps something, means the
odometry is slipping; a constant offset from the first line on means the
spawn pose given to the tour manager does not match the real spawn.
"""

import argparse
import math
from pathlib import Path
import re
import subprocess
import sys

from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
import yaml

DEFAULT_BUILDING = Path(__file__).resolve().parent.parent / 'config' / 'building.yaml'


def yaw_of(q):
    """Return the yaw (rad) of a quaternion message."""
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def parse_pose(text, model):
    """
    Return (x, y, yaw) of ``model`` from ``gz topic -e`` text of a Pose_V message.

    The text has one ``pose { name: "..." position { x: .. } orientation { .. } }``
    block per entity; missing fields are zero.
    """
    for block in re.split(r'\npose \{', '\n' + text):
        if f'name: "{model}"' not in block.split('position')[0]:
            continue
        values = {}
        for part in ('position', 'orientation'):
            match = re.search(part + r' \{([^}]*)\}', block)
            for axis in 'xyzw':
                found = re.search(rf'\b{axis}: (-?[0-9.eE+-]+)', match.group(1)) if match else None
                values[part + axis] = float(found.group(1)) if found else (
                    1.0 if part == 'orientation' and axis == 'w' else 0.0)
        qx, qy, qz, qw = (values['orientation' + a] for a in 'xyzw')
        yaw = math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))
        return values['positionx'], values['positiony'], yaw
    return None


def wrap(angle):
    """Wrap an angle to [-pi, pi)."""
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


class DriftChecker(Node):
    """Subscribe to odometry and Gazebo's model pose and print the difference."""

    def __init__(self, spawn, model, odom_topic='odom'):
        """Store the spawn pose (building frame) and the Gazebo model name."""
        super().__init__('odom_drift_checker')
        self.spawn = spawn
        self.model = model
        self.odom = None
        self.truth = None
        self.worst_yaw = 0.0
        self.last_yaws = None          # (odometry yaw, true yaw) at the last report
        self.turn_odom = 0.0           # summed |turn| while turning, odometry
        self.turn_truth = 0.0          # ... and truth
        print(f'  odometry topic: {odom_topic}')
        self.create_subscription(Odometry, odom_topic, self.on_odom, qos_profile_sensor_data)
        self.topic = None              # set by main()
        self.create_timer(2.0, self.report)
        print('  odometry (building frame)   |  Gazebo truth             |  error')

    def on_odom(self, msg):
        """Store the odometry pose."""
        p = msg.pose.pose
        self.odom = (p.position.x, p.position.y, yaw_of(p.orientation))

    def read_truth(self):
        """Read one pose message from Gazebo and store the model's world pose."""
        try:
            out = subprocess.run(['gz', 'topic', '-e', '-t', self.topic, '-n', '1'],
                                 capture_output=True, text=True, timeout=5).stdout
        except (OSError, subprocess.TimeoutExpired):
            return
        pose = parse_pose(out, self.model)
        if pose is None and out and not getattr(self, 'warned', False):
            names = sorted(set(re.findall(r'name: "([^"]+)"', out)))[:12]
            print(f'  no "{self.model}" in {self.topic}; names seen: {", ".join(names)} '
                  '(use --model NAME)')
            self.warned = True
        if pose is not None:
            self.truth = pose

    def report(self):
        """Print odometry in building coordinates next to the truth."""
        self.read_truth()
        if self.odom is None or self.truth is None:
            print(f'  waiting for /odom ({self.odom is not None}) and '
                  f'{self.topic} ({self.truth is not None}) ...')
            return
        sx, sy, syaw = self.spawn
        ox, oy, oyaw = self.odom
        bx = sx + math.cos(syaw) * ox - math.sin(syaw) * oy
        by = sy + math.sin(syaw) * ox + math.cos(syaw) * oy
        byaw = wrap(syaw + oyaw)
        tx, ty, tyaw = self.truth
        dist = math.hypot(bx - tx, by - ty)
        dyaw = math.degrees(wrap(byaw - tyaw))
        self.worst_yaw = max(self.worst_yaw, abs(dyaw))
        if self.last_yaws is not None:
            d_odom = abs(wrap(oyaw - self.last_yaws[0]))
            d_true = abs(wrap(tyaw - self.last_yaws[1]))
            if d_true > math.radians(3.0):
                self.turn_odom += d_odom
                self.turn_truth += d_true
        self.last_yaws = (oyaw, tyaw)
        flag = '  <-- drifting' if dist > 0.3 or abs(dyaw) > 10.0 else ''
        if self.turn_truth > math.radians(45.0):
            flag += f'  [turn ratio {self.turn_odom / self.turn_truth:.3f} over ' \
                    f'{math.degrees(self.turn_truth):.0f} deg]'
        print(f'  ({bx:6.2f}, {by:5.2f}, {math.degrees(byaw):6.1f} deg) | '
              f'({tx:6.2f}, {ty:5.2f}, {math.degrees(tyaw):6.1f} deg) | '
              f'{dist:4.2f} m {dyaw:+6.1f} deg (worst {self.worst_yaw:.1f}){flag}', flush=True)


def main(argv=None):
    """Command-line entry point."""
    parser = argparse.ArgumentParser(description='Compare odometry with Gazebo truth.')
    parser.add_argument('--spawn', nargs=3, type=float, metavar=('X', 'Y', 'YAW'))
    parser.add_argument('--building', default=str(DEFAULT_BUILDING))
    parser.add_argument('--model', default='turtlebot4')
    parser.add_argument('--world', default='tour_building', help='Gazebo world name')
    parser.add_argument('--odom-topic', default='odom',
                        help='odom (raw) or odom_corrected (after the correction)')
    args = parser.parse_args(argv)
    if args.spawn:
        spawn = tuple(args.spawn)
    else:
        with open(args.building, encoding='utf-8') as handle:
            s = yaml.safe_load(handle)['spawn']
        spawn = (s['x'], s['y'], s.get('yaw', 0.0))
    rclpy.init()
    node = DriftChecker(spawn, args.model, args.odom_topic)
    node.topic = f'/world/{args.world}/pose/info'
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    sys.exit(main())
