#!/usr/bin/env python3
"""
Place or remove a test box in the running Gazebo world (B2 testing).

    python3 tools/place_box.py 2.5 0.7                 # 0.3 m box at (2.5, 0.7)
    python3 tools/place_box.py 2.5 0.7 --size 0.4 --name box2
    python3 tools/place_box.py --remove                # removes "test_box"

The box is static and 0.5 m tall, so the lidar (about 0.2 m up) sees it.
Uses the ``gz service`` command line tool, the same way the controller
removes the dock. The disruption injector (B4) will do this on a schedule.
"""

import argparse
import subprocess
import sys

BOX_SDF = ('<sdf version="1.8"><model name="{name}"><static>true</static>'
           '<pose>{x} {y} {half} 0 0 0</pose><link name="link">'
           '<collision name="collision"><geometry><box><size>{s} {s} {h}</size></box>'
           '</geometry></collision>'
           '<visual name="visual"><geometry><box><size>{s} {s} {h}</size></box></geometry>'
           '<material><ambient>0.8 0.3 0.2 1</ambient><diffuse>0.8 0.3 0.2 1</diffuse>'
           '</material></visual></link></model></sdf>')


def gz_call(service, reqtype, request):
    """Call a Gazebo service and return True if it answered ``data: true``."""
    command = ['gz', 'service', '-s', service, '--reqtype', reqtype,
               '--reptype', 'gz.msgs.Boolean', '--timeout', '5000', '--req', request]
    result = subprocess.run(command, capture_output=True, text=True, timeout=15)
    print(result.stdout.strip() or result.stderr.strip())
    return result.returncode == 0 and 'true' in result.stdout


def main(argv=None):
    """Command-line entry point."""
    parser = argparse.ArgumentParser(description='Place or remove a test box in Gazebo.')
    parser.add_argument('x', nargs='?', type=float)
    parser.add_argument('y', nargs='?', type=float)
    parser.add_argument('--size', type=float, default=0.3, help='box side (m)')
    parser.add_argument('--height', type=float, default=0.5, help='box height (m)')
    parser.add_argument('--name', default='test_box')
    parser.add_argument('--world', default='tour_building')
    parser.add_argument('--remove', action='store_true')
    args = parser.parse_args(argv)

    if args.remove:
        ok = gz_call(f'/world/{args.world}/remove', 'gz.msgs.Entity',
                     f'name: "{args.name}" type: MODEL')
    else:
        if args.x is None or args.y is None:
            parser.error('give x and y, or --remove')
        sdf = BOX_SDF.format(name=args.name, x=args.x, y=args.y, s=args.size,
                             h=args.height, half=args.height / 2.0)
        escaped = sdf.replace('\\', '\\\\').replace('"', '\\"')
        ok = gz_call(f'/world/{args.world}/create', 'gz.msgs.EntityFactory',
                     f'sdf: "{escaped}"')
    print('done' if ok else 'FAILED (check the world name with: gz service -l | grep create)')
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
