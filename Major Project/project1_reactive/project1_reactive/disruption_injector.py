"""
Gazebo disruption injector (work package B4).

Spawns the seeded disruptions of one run into the running Gazebo world at the
right tour time, so a Gazebo tour meets the same blockages (and, optionally,
crowds) as the headless simulator with the same seed:

* blockage -- a wall across the hall at the segment's ``block`` rectangle,
  taller than the lidar;
* crowd    -- a few standing cylinders (people) in the segment, leaving a gap,
  removed again when the crowd window ends (``spawn_crowds:=true``).

The tour clock comes from ``tour/status`` (published by the tour manager).
Models are spawned with ``ros2 run ros_gz_sim create`` and removed with the
``/world/<world>/remove`` Gazebo service. Run with ``dry_run:=true`` first to
see the commands without touching the simulation.

Parameters: ``world`` (default tour_building), ``building_file``,
``disruptions_file`` (JSON from tools/run_experiments.py), or ``seed`` and
``budget_min`` to generate the same disruptions on the fly.
"""

import json
from pathlib import Path
import subprocess

from ament_index_python.packages import get_package_share_directory
from project1_reactive.tour.building import Building
from project1_reactive.tour.sim import Disruptions, make_disruptions
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.node import Node
from std_msgs.msg import String

BOX_SDF = ('<sdf version="1.8"><model name="{name}"><static>true</static><link name="link">'
           '<collision name="c"><geometry><box><size>{sx:.3f} {sy:.3f} {sz:.3f}</size></box>'
           '</geometry></collision><visual name="v"><geometry><box><size>{sx:.3f} {sy:.3f} '
           '{sz:.3f}</size></box></geometry><material><ambient>0.75 0.45 0.2 1</ambient>'
           '<diffuse>0.75 0.45 0.2 1</diffuse></material></visual></link></model></sdf>')
PERSON_SDF = ('<sdf version="1.8"><model name="{name}"><static>true</static><link name="link">'
              '<collision name="c"><geometry><cylinder><radius>0.2</radius><length>1.7</length>'
              '</cylinder></geometry></collision><visual name="v"><geometry><cylinder>'
              '<radius>0.2</radius><length>1.7</length></cylinder></geometry><material>'
              '<ambient>0.3 0.3 0.8 1</ambient><diffuse>0.3 0.3 0.8 1</diffuse></material>'
              '</visual></link></model></sdf>')


class DisruptionInjector(Node):
    """Spawn and remove disruption models as the tour clock passes their times."""

    def __init__(self):
        """Load the building and the disruptions, and follow the tour clock."""
        super().__init__('disruption_injector')
        defaults = {'world': 'tour_building', 'building_file': '', 'disruptions_file': '',
                    'seed': 101, 'budget_min': 30.0, 'intensity': 'medium',
                    'spawn_crowds': False, 'dry_run': False}
        for name, value in defaults.items():
            if isinstance(value, float):        # budget_min:=30 arrives as an integer
                self.declare_parameter(name, value, ParameterDescriptor(dynamic_typing=True))
            else:
                self.declare_parameter(name, value)
        p = {name: self.get_parameter(name).value for name in defaults}
        for name, value in defaults.items():
            if isinstance(value, float):
                p[name] = float(p[name])
        self.params = p
        path = p['building_file'] or str(
            Path(get_package_share_directory('project1_reactive')) / 'config' / 'building.yaml')
        self.building = Building.load(path)
        if p['disruptions_file']:
            text = Path(p['disruptions_file']).expanduser().read_text(encoding='utf-8')
            self.dis = Disruptions.from_json(text)
        else:
            self.dis = make_disruptions(p['seed'], self.building, p['budget_min'] * 60.0,
                                        p['intensity'])
        self.done = set()
        self.create_subscription(String, 'tour/status', self.on_status, 10)
        self.get_logger().info(f'Disruptions: blocks={self.dis.blocks}, crowds={self.dis.crowds}')

    def on_status(self, msg):
        """Check the tour clock and inject what is due."""
        t = json.loads(msg.data).get('t', 0.0)
        for seg, t_appear in self.dis.blocks:
            key = ('block', seg)
            if t >= t_appear and key not in self.done:
                self.done.add(key)
                x0, y0, x1, y1 = self.building.segments[seg]['block']
                self.spawn(BOX_SDF.format(name=f'block_{seg}', sx=x1 - x0, sy=y1 - y0, sz=0.6),
                           f'block_{seg}', (x0 + x1) / 2.0, (y0 + y1) / 2.0, 0.3)
        if not self.params['spawn_crowds']:
            return
        for k, (seg, t_start, t_end, _factor) in enumerate(self.dis.crowds):
            names = [f'crowd{k}_{i}' for i in range(4)]
            if t_start <= t < t_end and ('crowd_on', k) not in self.done:
                self.done.add(('crowd_on', k))
                for name, (x, y) in zip(names, self.crowd_spots(seg)):
                    self.spawn(PERSON_SDF.format(name=name), name, x, y, 0.85)
            if t >= t_end and ('crowd_off', k) not in self.done and ('crowd_on', k) in self.done:
                self.done.add(('crowd_off', k))
                for name in names:
                    self.remove(name)

    def crowd_spots(self, seg):
        """Return four positions in a hall segment that leave a passable gap."""
        x0, y0, x1, y1 = self.building.segments[seg]['area']
        cx, cy = (x0 + x1) / 2.0, (y0 + y1) / 2.0
        if x1 - x0 > y1 - y0:            # east-west hall: people near the walls, staggered
            return [(cx - 1.0, y0 + 0.3), (cx - 0.3, y1 - 0.3), (cx + 0.4, y0 + 0.3),
                    (cx + 1.1, y1 - 0.3)]
        return [(x0 + 0.3, cy - 1.0), (x1 - 0.3, cy - 0.3), (x0 + 0.3, cy + 0.4),
                (x1 - 0.3, cy + 1.1)]

    def run(self, cmd):
        """Run a command (or just print it in dry-run mode)."""
        self.get_logger().info(('DRY RUN: ' if self.params['dry_run'] else '') + ' '.join(cmd))
        if self.params['dry_run']:
            return
        try:
            subprocess.Popen(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        except OSError as err:
            self.get_logger().error(f'Could not run {cmd[0]}: {err}')

    def spawn(self, sdf, name, x, y, z):
        """Spawn a model in the Gazebo world."""
        self.run(['ros2', 'run', 'ros_gz_sim', 'create', '-world', self.params['world'],
                  '-name', name, '-string', sdf, '-x', f'{x:.3f}', '-y', f'{y:.3f}',
                  '-z', f'{z:.3f}'])

    def remove(self, name):
        """Remove a model from the Gazebo world."""
        world = self.params['world']
        self.run(['gz', 'service', '-s', f'/world/{world}/remove', '--reqtype', 'gz.msgs.Entity',
                  '--reptype', 'gz.msgs.Boolean', '--timeout', '2000',
                  '--req', f'name: "{name}" type: MODEL'])


def main(args=None):
    """Start the injector and spin until Ctrl+C."""
    rclpy.init(args=args)
    node = DisruptionInjector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
