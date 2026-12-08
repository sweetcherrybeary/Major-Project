#!/usr/bin/env python3
"""
Send a hand-made path to FollowPath and report how it went (B2 testing).

Waypoints can be stop ids (S1 ... S10) or junction names (SW, S, N, ...)
from building.yaml, or explicit coordinates "x,y" in building meters:

    python3 tools/send_path.py S7                 # straight east along H_S1
    python3 tools/send_path.py S S3               # via junction S, up the cross-hall
    python3 tools/send_path.py 4.0,0.85
    python3 tools/send_path.py --cancel           # empty path: wander again

The controller expects paths in the ODOMETRY frame (the tour manager
converts them), so this script converts building coordinates to odometry
with MapFrame and the start pose: by default the spawn pose in building.yaml;
pass --start X Y YAW if you launched with a different x, y, yaw. When the
last waypoint is a stop, the robot also turns to that stop's talk heading.

It publishes one nav_msgs/Path on tour/goal_path, then prints tour/nav_status
until the robot arrives, gets stuck, or --timeout wall seconds pass. Run it
with ROS sourced, from the package folder, while the simulation is running.
No A* here: choose waypoints that follow the halls (junctions are corners).
"""

import argparse
import json
import math
from pathlib import Path as FilePath
import sys
import time

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path
from project1_reactive.geometry import MapFrame
import rclpy
from rclpy.node import Node
from std_msgs.msg import String
import yaml

DEFAULT_BUILDING = FilePath(__file__).resolve().parent.parent / 'config' / 'building.yaml'


def resolve_points(names, building):
    """Turn stop ids, junction names or "x,y" strings into (x, y) tuples."""
    stops = {stop['id']: (stop['x'], stop['y']) for stop in building.get('stops', [])}
    junctions = {name: tuple(xy) for name, xy in building.get('junctions', {}).items()}
    points = []
    for name in names:
        if name in stops:
            points.append(stops[name])
        elif name in junctions:
            points.append(junctions[name])
        else:
            try:
                x, y = (float(v) for v in name.split(','))
            except ValueError:
                raise SystemExit(f'unknown waypoint "{name}": use a stop id, '
                                 f'a junction ({", ".join(junctions)}) or x,y')
            points.append((x, y))
    return points


def main(argv=None):
    """Command-line entry point."""
    parser = argparse.ArgumentParser(description='Send a path to FollowPath.')
    parser.add_argument('waypoints', nargs='*', help='stop ids, junctions or x,y')
    parser.add_argument('--cancel', action='store_true', help='send an empty path')
    parser.add_argument('--building', default=str(DEFAULT_BUILDING))
    parser.add_argument('--start', nargs=3, type=float, metavar=('X', 'Y', 'YAW'),
                        help='start pose used at launch (default: spawn in building.yaml)')
    parser.add_argument('--namespace', default='', help='robot namespace, e.g. /tb4_3')
    parser.add_argument('--timeout', type=float, default=600.0,
                        help='wall seconds to wait for arrived/stuck (slow sims need long)')
    args = parser.parse_args(argv)
    if not args.waypoints and not args.cancel:
        parser.error('give waypoints, or --cancel')

    with open(args.building, 'r', encoding='utf-8') as handle:
        building = yaml.safe_load(handle)
    points = [] if args.cancel else resolve_points(args.waypoints, building)
    if args.start:
        start = args.start
    else:
        spawn = building['spawn']
        start = (spawn['x'], spawn['y'], spawn.get('yaw', 0.0))
    frame = MapFrame(*start)
    stop_yaws = {stop['id']: stop['yaw'] for stop in building.get('stops', [])}
    final_yaw = stop_yaws.get(args.waypoints[-1]) if args.waypoints else None

    rclpy.init()
    node = Node('send_path')
    prefix = args.namespace.rstrip('/') + '/' if args.namespace else ''
    publisher = node.create_publisher(Path, prefix + 'tour/goal_path', 10)
    result = {}

    def on_status(msg):
        status = json.loads(msg.data)
        if not result.get('sent'):
            return
        if status['state'] == 'moving':
            result['seen_moving'] = True
        if not result.get('seen_moving'):
            return                          # an old status from before this path
        if status != result.get('last'):
            print(f'  nav_status: {status}')
        result['last'] = status

    node.create_subscription(String, prefix + 'tour/nav_status', on_status, 10)

    start = time.monotonic()
    while publisher.get_subscription_count() == 0 and time.monotonic() - start < 10.0:
        rclpy.spin_once(node, timeout_sec=0.1)
    if publisher.get_subscription_count() == 0:
        print('No subscriber on tour/goal_path: is the reactive_controller running?')
        return 1

    msg = Path()
    msg.header.frame_id = 'odom'
    msg.header.stamp = node.get_clock().now().to_msg()
    for x, y in points:
        ox, oy, _ = frame.to_odom(x, y)
        pose = PoseStamped()
        pose.header.frame_id = 'odom'
        pose.pose.position.x = float(ox)
        pose.pose.position.y = float(oy)
        msg.poses.append(pose)              # zero orientation = no final turn
    if msg.poses and final_yaw is not None:
        _, _, oyaw = frame.to_odom(0.0, 0.0, final_yaw)
        msg.poses[-1].pose.orientation.z = math.sin(oyaw / 2.0)
        msg.poses[-1].pose.orientation.w = math.cos(oyaw / 2.0)
    result['sent'] = True
    publisher.publish(msg)
    if not points:
        print('Sent an empty path (cancel).')
        for _ in range(10):
            rclpy.spin_once(node, timeout_sec=0.1)
        return 0
    print('Sent path (building frame): '
          + ' -> '.join(f'({x:.2f}, {y:.2f})' for x, y in points)
          + f'   [start pose {start[0]:g}, {start[1]:g}, {start[2]:g}]')

    sent = time.monotonic()
    while time.monotonic() - sent < args.timeout:
        rclpy.spin_once(node, timeout_sec=0.2)
        state = result.get('last', {}).get('state')
        if state in ('arrived', 'stuck'):
            break
    elapsed = time.monotonic() - sent
    last = result.get('last', {})
    print(f'Result: {last.get("state", "no status")} after {elapsed:.0f} wall s, '
          f'distance to goal {last.get("dist_to_goal", "?")} m '
          f'(odometry estimate; within 0.3 m counts as arrived)')
    node.destroy_node()
    rclpy.shutdown()
    return 0 if last.get('state') == 'arrived' else 1


if __name__ == '__main__':
    sys.exit(main())
