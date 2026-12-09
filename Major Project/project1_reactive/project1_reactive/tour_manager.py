"""
ROS 2 tour manager (work package B3): runs a tour on the robot.

It is the conductor between the deliberative layer (scheduler, time monitor,
policies; pure Python in ``tour/``) and the reactive controller:

    WAIT -> START (plan) -> NAVIGATE (publish path, watch nav status)
         -> TALK (stand still for the talk time) -> next stop ... -> END -> DONE

The tour clock runs ``time_scale`` times faster than the node's clock (D5),
so a 30-minute tour takes 10 clock minutes at time scale 3. In Gazebo the node
clock is simulation time (``use_sim_time``): when the simulator runs slower
than real time the tour clock slows down with it, so the robot's speed and the
plan's travel times stay consistent. On the real robot it is the wall clock. The policy gets the
same events as in the headless simulator: START, ARRIVED, TALK_DONE,
BLOCKED and TICK.

Topics (relative, so a robot namespace applies):

    in : odom (nav_msgs/Odometry), tour/nav_status (String, JSON from the
         controller), active_behavior (String), tour/start (std_msgs/Empty)
    out: tour/goal_path (nav_msgs/Path, odom frame), tour/planned_route,
         tour/talk, tour/event (JSON), tour/status (JSON, 1 Hz),
         tour/markers (visualization_msgs/MarkerArray for RViz)

Frames: the planner works in building coordinates. ``frame_mode`` says how
odometry maps onto the building: ``spawn`` (Gazebo: the odometry origin is the
spawn pose ``start_x/y/yaw``) or ``here`` (real robot: the robot stands on the
taped start mark at ``start_x/y/yaw`` when the tour starts).

A blocked hall is found the reactive way: FollowPath reports ``stuck``, the
manager marks the hall segment ahead as blocked and asks the policy to replan.

If ``disruptions_file`` is given (written by tools/run_experiments.py or
make_disruptions), the manager prints a cue at each blockage time, so a person
can place the box on the real course at the right moment.
"""

import csv
import json
import math
from pathlib import Path
import time

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path as PathMsg
from project1_reactive.geometry import MapFrame, yaw_from_quaternion
from project1_reactive.tour.astar import plan_path, polyline_length, segment_lengths
from project1_reactive.tour.building import Building
from project1_reactive.tour.policies import (ARRIVED, BLOCKED, make_policy, START,
                                             TALK_DONE, TICK)
from project1_reactive.tour.scheduler import Scheduler
from project1_reactive.tour.sim import Disruptions
from project1_reactive.tour.tour_types import TourState
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Empty, String
from visualization_msgs.msg import Marker, MarkerArray

PARAMETERS = {
    'building_file': '',                 # '' = config/building.yaml in this package
    'policy': 'adaptive',                # adaptive | fixed | naive
    'budget_min': 30.0,                  # tour length T in tour minutes
    'time_scale': 0.0,                   # 0 = use the building file's value
    'robot_speed': 0.0,                  # m/s for planning; 0 = building file's value
    'start_x': math.nan,                 # building frame; nan = building spawn pose
    'start_y': math.nan,
    'start_yaw': math.nan,
    'frame_mode': 'spawn',               # spawn (Gazebo) | here (real robot)
    'auto_start': True,                  # start once the controller is running
    'start_delay_s': 3.0,                # wall seconds after the controller starts
    'tick_s': 5.0,                       # tour seconds between monitor checks
    'max_tour_factor': 2.0,              # end a tour that is still running at this x budget
    'seed': 0,                           # only used to name the log files
    'disruptions_file': '',              # optional: print cues for a person
    'log_dir': '~/tour_logs',
    'odom_topic': 'odom',
    'odom_frame': 'odom',
}


class TourManager(Node):
    """Run one tour with a policy and log everything."""

    def __init__(self):
        """Load the building, create the policy and wire up the topics."""
        super().__init__('tour_manager')
        for name, default in PARAMETERS.items():
            if isinstance(default, float):
                # Launch arguments like budget_min:=30 arrive as integers:
                # accept any number for decimal settings and convert below.
                self.declare_parameter(name, default,
                                       ParameterDescriptor(dynamic_typing=True))
            else:
                self.declare_parameter(name, default)
        p = {name: self.get_parameter(name).value for name in PARAMETERS}
        for name, default in PARAMETERS.items():
            if isinstance(default, float):
                p[name] = float(p[name])
        self.params = p

        path = p['building_file'] or str(
            Path(get_package_share_directory('project1_reactive')) / 'config' / 'building.yaml')
        self.building = Building.load(path)
        if p['time_scale'] > 0.0:
            self.building.time_scale = p['time_scale']
        if p['robot_speed'] > 0.0:
            self.building.robot_speed = p['robot_speed']
        sx, sy, syaw = self.building.spawn
        self.start_pose = (sx if math.isnan(p['start_x']) else p['start_x'],
                           sy if math.isnan(p['start_y']) else p['start_y'],
                           syaw if math.isnan(p['start_yaw']) else p['start_yaw'])
        self.frame = MapFrame(*self.start_pose)
        self.scheduler = Scheduler(self.building)
        self.policy = make_policy(p['policy'], self.scheduler)
        self.disruptions = None
        if p['disruptions_file']:
            text = Path(p['disruptions_file']).expanduser().read_text(encoding='utf-8')
            self.disruptions = Disruptions.from_json(text)
        self.cued = set()

        self.phase = 'WAIT'
        self.odom = None
        self.controller_ready_at = None
        self.t0 = None
        self.state = None
        self.events = []
        self.value = 0.0
        self.full_talks = 0
        self.blocks_met = 0
        self.finish_t = math.nan
        self.target = None
        self.path_map = []
        self.path_id = 0.0
        self.leg = {}
        self.talk_end = 0.0
        self.next_tick = 0.0
        self.nav = {}

        self.path_pub = self.create_publisher(PathMsg, 'tour/goal_path', 10)
        self.route_pub = self.create_publisher(PathMsg, 'tour/planned_route', 10)
        self.talk_pub = self.create_publisher(String, 'tour/talk', 10)
        self.event_pub = self.create_publisher(String, 'tour/event', 10)
        self.status_pub = self.create_publisher(String, 'tour/status', 10)
        self.marker_pub = self.create_publisher(MarkerArray, 'tour/markers', 10)
        self.create_subscription(Odometry, p['odom_topic'], self.on_odom, qos_profile_sensor_data)
        self.create_subscription(String, 'tour/nav_status', self.on_nav_status, 10)
        self.create_subscription(String, 'active_behavior', self.on_active_behavior, 10)
        self.create_subscription(Empty, 'tour/start', self.on_start_request, 10)
        self.create_timer(0.1, self.step)
        self.create_timer(1.0, self.publish_status)
        self.get_logger().info(
            f'Tour manager ready: policy={p["policy"]}, budget={p["budget_min"]} tour-min, '
            f'time scale={self.building.time_scale}, building={self.building.name}.')

    # ------------------------------------------------------------------
    # Clock, pose, logging
    # ------------------------------------------------------------------
    def clock_s(self):
        """Return the node clock in seconds (simulation time in Gazebo)."""
        return self.get_clock().now().nanoseconds * 1e-9

    def tour_time(self):
        """Return the tour clock in tour seconds (0 before the start)."""
        if self.t0 is None:
            return 0.0
        return (self.clock_s() - self.t0) * self.building.time_scale

    def pose_map(self):
        """Return the robot's (x, y, yaw) in the building frame."""
        ox, oy, oyaw = self.odom
        return self.frame.to_map(ox, oy, oyaw)

    def sync(self, at_stop='', leg_remaining_s=math.nan):
        """Update the shared TourState from the clock and odometry."""
        x, y, _ = self.pose_map()
        s = self.state
        s.t_now, s.x, s.y = self.tour_time(), x, y
        s.at_stop = at_stop
        s.leg_remaining_s = leg_remaining_s
        return s

    def log(self, kind, **detail):
        """Record an event, publish it and print it."""
        entry = {'t': round(self.tour_time(), 1), 'event': kind}
        plan = detail.pop('plan', None)
        if plan is not None:
            entry['plan'] = [f'{i.stop_id}:{i.talk}' for i in plan.items]
            entry['predicted_finish_s'] = round(plan.predicted_finish_s, 1)
            entry['planning_ms'] = round(plan.planning_ms, 2)
            entry['mode'] = self.policy.monitor.mode
        entry.update(detail)
        self.events.append(entry)
        if rclpy.ok():
            self.event_pub.publish(String(data=json.dumps(entry)))
            self.get_logger().info(json.dumps(entry))
        else:                               # shutting down (Ctrl+C): just print it
            print(json.dumps(entry), flush=True)

    # ------------------------------------------------------------------
    # Callbacks
    # ------------------------------------------------------------------
    def on_odom(self, msg):
        """Store the latest odometry pose."""
        q = msg.pose.pose.orientation
        self.odom = (msg.pose.pose.position.x, msg.pose.pose.position.y,
                     yaw_from_quaternion(q.x, q.y, q.z, q.w))

    def on_active_behavior(self, _msg):
        """Note that the controller has undocked and runs its behaviors."""
        if self.controller_ready_at is None:
            self.controller_ready_at = time.monotonic()

    def on_start_request(self, _msg):
        """Start the tour now (manual start)."""
        if self.phase == 'WAIT' and self.odom is not None:
            self.start_tour()

    def on_nav_status(self, msg):
        """React to FollowPath reaching the stop or getting stuck."""
        try:
            self.nav = json.loads(msg.data)
        except ValueError:
            return
        if self.phase != 'NAVIGATE' or abs(self.nav.get('path_id', -1) - self.path_id) > 1e-6:
            return
        if self.nav.get('state') == 'arrived':
            self.on_arrived()
        elif self.nav.get('state') == 'stuck':
            self.on_stuck()

    # ------------------------------------------------------------------
    # The tour
    # ------------------------------------------------------------------
    def step(self):
        """Run the main loop once (10 Hz)."""
        if self.phase == 'WAIT':
            ready = self.controller_ready_at is not None and \
                time.monotonic() - self.controller_ready_at >= self.params['start_delay_s']
            if self.params['auto_start'] and ready and self.odom is not None:
                self.start_tour()
            return
        if self.phase == 'DONE':
            return
        t = self.tour_time()
        if t > self.params['max_tour_factor'] * self.state.budget_s > 0.0:
            self.get_logger().warn(
                f'Tour still running at {t / 60.0:.1f} tour min '
                f'({self.params["max_tour_factor"]:g} x the budget): ending it as timed out.')
            self.finish_tour(ended='timeout')
            return
        self.give_cues(t)
        if self.phase == 'TALK' and t >= self.talk_end:
            self.finish_talk()
        elif self.phase == 'NAVIGATE' and t >= self.next_tick:
            self.next_tick = t + self.params['tick_s']
            dist = self.nav.get('dist_to_goal')
            if dist is None:
                x, y, _ = self.pose_map()
                dist = polyline_length([(x, y)] + self.path_map[1:])
            left = dist * self.building.seconds_per_meter * self.mean_multiplier()
            info = {'leg_elapsed_s': t - self.leg['start'], 'leg_estimate_s': self.leg['estimate'],
                    'seg_lengths': self.leg['seglens']}
            plan = self.policy.on_event(TICK, self.sync(leg_remaining_s=left), info)
            if plan is not None:
                self.log('plan', reason=self.policy.last_reason, plan=plan)
                self.go_next()

    def start_tour(self):
        """Fix the frame, start the clock and make the first plan."""
        if self.params['frame_mode'] == 'here':
            self.frame.set_reference(*self.odom, *self.start_pose)
        self.t0 = self.clock_s()
        x, y, _ = self.pose_map()
        self.state = TourState(t_now=0.0, x=x, y=y,
                               budget_s=self.params['budget_min'] * 60.0)
        plan = self.policy.on_event(START, self.sync())
        self.planned_value = plan.predicted_value
        self.log('plan', reason='start', plan=plan)
        self.publish_markers()
        self.go_next()

    def go_next(self):
        """Send the robot to the first item of the current plan."""
        while True:
            item = self.policy.plan.next_item()
            if item is None:
                self.finish_tour()
                return
            b = self.building
            goal = b.entrance_xy if item.stop_id == 'END' else \
                (b.stops[item.stop_id].x, b.stops[item.stop_id].y)
            x, y, _ = self.pose_map()
            result = plan_path(b, (x, y), goal, self.state.blocked)
            if result is not None:
                break
            self.log('unreachable', stop=item.stop_id)
            self.policy.plan.items.pop(0)
        points, _ = result
        self.target = item.stop_id
        self.path_map = points
        self.scheduler.travel.set_position(x, y, self.state.blocked)
        estimate = self.scheduler.travel.time('POS', item.stop_id, self.state.blocked,
                                              self.state.leg_multiplier)
        t = self.tour_time()
        self.leg = {'start': t, 'estimate': estimate,
                    'seglens': segment_lengths(b, points)}
        self.next_tick = t + self.params['tick_s']
        final_yaw = None if item.stop_id == 'END' else b.stops[item.stop_id].yaw
        self.publish_path(points, final_yaw)
        self.phase = 'NAVIGATE'
        self.log('go', stop=item.stop_id, estimate_s=round(estimate, 1),
                 length_m=round(polyline_length(points), 2))

    def on_arrived(self):
        """Handle arrival at the target."""
        t = self.tour_time()
        if self.target == 'END':
            self.finish_t = t
            self.finish_tour()
            return
        info = {'actual_s': t - self.leg['start'], 'estimate_s': self.leg['estimate'],
                'seg_lengths': self.leg['seglens']}
        self.log('arrived', stop=self.target, actual_s=round(info['actual_s'], 1))
        plan = self.policy.on_event(ARRIVED, self.sync(at_stop=self.target), info)
        if plan is not None:
            self.log('plan', reason='arrived', plan=plan)
        item = self.policy.plan.next_item()
        if item is None or item.stop_id != self.target:
            self.log('skipped', stop=self.target)
            self.go_next()
            return
        stop = self.building.stops[self.target]
        self.talk_item = item
        self.talk_end = t + stop.talk_s(item.talk)
        self.phase = 'TALK'
        self.talk_pub.publish(String(data=f'{self.target} {item.talk}'))
        self.log('talk_start', stop=self.target, talk=item.talk)

    def finish_talk(self):
        """End the talk: count it and move on."""
        t = self.tour_time()
        stop = self.building.stops[self.target]
        item = self.talk_item
        self.state.visited.add(self.target)
        if t <= self.state.budget_s:
            self.value += stop.talk_value(item.talk, self.scheduler.full_bonus)
            self.full_talks += item.talk == 'full'
        self.talk_pub.publish(String(data='end'))
        self.log('talk', stop=self.target, talk=item.talk)
        self.policy.plan.items.pop(0)
        plan = self.policy.on_event(TALK_DONE, self.sync(at_stop=self.target))
        if plan is not None:
            self.log('plan', reason='talk_done', plan=plan)
        self.publish_markers()
        self.go_next()

    def on_stuck(self):
        """Mark the hall ahead as blocked after a stuck report, and replan."""
        seg = self.segment_ahead()
        if seg is None:
            self.log('stuck_no_segment')
            self.go_next()                         # try the same path again
            return
        self.state.blocked.add(seg)
        self.blocks_met += 1
        self.log('blocked', segment=seg)
        plan = self.policy.on_event(BLOCKED, self.sync())
        if plan is not None:
            self.log('plan', reason='blocked', plan=plan)
        self.go_next()

    def segment_ahead(self):
        """Return the unblocked hall segment just ahead of the robot on its path."""
        b = self.building
        x, y, _ = self.pose_map()
        known = self.state.blocked
        best = None
        for px, py in self.path_map:
            if math.hypot(px - x, py - y) > 1.5:
                continue
            seg = b.segment_at(px, py)
            if seg is None or seg in known:
                continue
            d = b.distance_to_block(x, y, seg)
            if best is None or d < best[0]:
                best = (d, seg)
        if best is not None:
            return best[1]
        seg = b.segment_at(x, y)
        return seg if seg not in known else None

    def finish_tour(self, ended='finished'):
        """
        End of the tour: log the summary row and stop for good.

        ``ended`` is 'finished' (back at the entrance), 'timeout' (still
        running at max_tour_factor x the budget) or 'interrupted' (Ctrl+C);
        in the last two cases the tour counts as late.
        """
        if self.phase in ('DONE', 'WAIT'):
            return
        self.phase = 'DONE'
        if math.isnan(self.finish_t):
            self.finish_t = self.tour_time()
        budget = self.state.budget_s
        stops = self.building.stops
        ms = self.policy.planning_ms or [0.0]
        row = {
            'policy': self.params['policy'], 'seed': self.params['seed'],
            'budget_min': self.params['budget_min'],
            'ended': ended,
            'on_time': ended == 'finished' and self.finish_t <= budget,
            'finish_s': round(self.finish_t, 1),
            'value': self.value, 'planned_value': self.planned_value,
            'required_visited': all(s in self.state.visited
                                    for s, st in stops.items() if st.required),
            'stops_visited': len(self.state.visited), 'full_talks': self.full_talks,
            'replans': self.policy.replans, 'blocks_met': self.blocks_met,
            'max_planning_ms': round(max(ms), 2),
            'mean_planning_ms': round(sum(ms) / len(ms), 2),
            'building': self.building.name,
        }
        self.log('finish', **row)
        self.write_logs(row)

    def write_logs(self, row):
        """Append the summary to runs.csv and save the event log."""
        out = Path(self.params['log_dir']).expanduser()
        out.mkdir(parents=True, exist_ok=True)
        stamp = time.strftime('%Y%m%d-%H%M%S')
        name = f"{row['policy']}_{row['budget_min']:g}min_seed{row['seed']}_{stamp}.json"
        (out / name).write_text(json.dumps({'row': row, 'events': self.events}, indent=1),
                                encoding='utf-8')
        csv_path = out / 'robot_runs.csv'
        if csv_path.exists():
            with open(csv_path, newline='', encoding='utf-8') as f:
                header = next(csv.reader(f), [])
            if header != list(row):         # columns changed: keep the old file aside
                csv_path.rename(out / f'robot_runs_before_{stamp}.csv')
        new = not csv_path.exists()
        with open(csv_path, 'a', newline='', encoding='utf-8') as f:
            writer = csv.DictWriter(f, fieldnames=list(row))
            if new:
                writer.writeheader()
            writer.writerow(row)
        message = f'Logs written to {out / name}'
        if rclpy.ok():
            self.get_logger().info(message)
        else:
            print(f'tour_manager: {message}', flush=True)

    def give_cues(self, t):
        """Print a cue when a scripted blockage is due (for a person on the real course)."""
        if self.disruptions is None:
            return
        for seg, t_appear in self.disruptions.blocks:
            if t >= t_appear and seg not in self.cued:
                self.cued.add(seg)
                self.get_logger().warn(f'CUE: place the blockage across hall {seg} NOW')
                self.log('cue_block', segment=seg)

    def mean_multiplier(self):
        """Length-weighted learned slowdown over the current leg."""
        seglens = self.leg.get('seglens') or {}
        total = sum(seglens.values()) or 1.0
        mult = self.state.leg_multiplier
        return sum(m * mult.get(s, 1.0) for s, m in seglens.items()) / total

    # ------------------------------------------------------------------
    # Publishing
    # ------------------------------------------------------------------
    def _path_msg(self, points, final_yaw=None):
        """Build a nav_msgs/Path in the odometry frame from building-frame points."""
        msg = PathMsg()
        stamp = self.get_clock().now().to_msg()
        msg.header.stamp = stamp
        msg.header.frame_id = self.params['odom_frame']
        for i, (x, y) in enumerate(points):
            ox, oy, _ = self.frame.to_odom(x, y)
            ps = PoseStamped()
            ps.header = msg.header
            ps.pose.position.x = ox
            ps.pose.position.y = oy
            if i == len(points) - 1 and final_yaw is not None:
                _, _, oyaw = self.frame.to_odom(x, y, final_yaw)
                ps.pose.orientation.z = math.sin(oyaw / 2.0)
                ps.pose.orientation.w = math.cos(oyaw / 2.0)
            else:
                ps.pose.orientation.w = 0.0
            msg.poses.append(ps)
        return msg

    def publish_path(self, points, final_yaw):
        """Send the leg to FollowPath and the whole planned route to RViz."""
        msg = self._path_msg(points, final_yaw)
        self.path_id = msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec
        self.path_pub.publish(msg)
        b = self.building
        route = list(points)
        for item in self.policy.plan.items[1:]:
            goal = b.entrance_xy if item.stop_id == 'END' else \
                (b.stops[item.stop_id].x, b.stops[item.stop_id].y)
            route.append(goal)
        self.route_pub.publish(self._path_msg(route))

    def publish_status(self):
        """Publish the tour clock, mode and slack once a second."""
        if self.state is None:
            return
        t = self.tour_time()
        mode, slack = self.policy.monitor.mode, math.nan
        if self.phase in ('NAVIGATE', 'TALK') and self.policy.plan is not None:
            assessment = self.policy.assess(self.sync())
            mode, slack = assessment.mode, assessment.slack_s
        status = {'t': round(t, 1), 'budget_s': self.state.budget_s, 'phase': self.phase,
                  'target': self.target, 'mode': mode,
                  'slack_s': None if math.isnan(slack) else round(slack, 1),
                  'value': self.value}
        self.status_pub.publish(String(data=json.dumps(status)))
        self.publish_markers(status)

    def publish_markers(self, status=None):
        """Show the stops and a status line in RViz."""
        arr = MarkerArray()
        frame = self.params['odom_frame']
        stamp = self.get_clock().now().to_msg()
        plan_ids = set(self.policy.plan.stop_ids()) if self.policy.plan else set()
        for i, stop in enumerate(self.building.stop_list()):
            m = Marker()
            m.header.frame_id, m.header.stamp = frame, stamp
            m.ns, m.id, m.type, m.action = 'stops', i, Marker.CYLINDER, Marker.ADD
            ox, oy, _ = self.frame.to_odom(stop.x, stop.y)
            m.pose.position.x, m.pose.position.y, m.pose.position.z = ox, oy, 0.02
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = 0.35
            m.scale.z = 0.04
            visited = self.state is not None and stop.id in self.state.visited
            if visited:
                m.color.r, m.color.g, m.color.b = 0.2, 0.7, 0.2
            elif stop.id in plan_ids:
                m.color.r, m.color.g, m.color.b = 0.15, 0.49, 0.88
            else:
                m.color.r, m.color.g, m.color.b = 0.6, 0.6, 0.6
            m.color.a = 0.9
            arr.markers.append(m)
        if status is not None:
            m = Marker()
            m.header.frame_id, m.header.stamp = frame, stamp
            m.ns, m.id, m.type, m.action = 'status', 0, Marker.TEXT_VIEW_FACING, Marker.ADD
            cx = (self.building.x_min + self.building.x_max) / 2.0
            ox, oy, _ = self.frame.to_odom(cx, self.building.y_max + 1.0)
            m.pose.position.x, m.pose.position.y, m.pose.position.z = ox, oy, 0.5
            m.pose.orientation.w = 1.0
            m.scale.z = 0.5
            m.color.r = m.color.g = m.color.b = 1.0
            m.color.a = 1.0
            slack = status['slack_s']
            slack_txt = 'n/a' if slack is None else f'{slack / 60.0:+.1f} min'
            m.text = (f"{status['phase']}  t={status['t'] / 60.0:.1f}/"
                      f"{status['budget_s'] / 60.0:.0f} min  mode={status['mode']}  "
                      f"slack={slack_txt}  value={status['value']:g}")
            arr.markers.append(m)
        self.marker_pub.publish(arr)


def main(args=None):
    """Start the tour manager and spin until Ctrl+C."""
    rclpy.init(args=args)
    node = TourManager()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        # Save what happened so far: the log is otherwise written only at the end.
        try:
            node.finish_tour(ended='interrupted')
        except Exception as error:      # noqa: B902 (never block shutdown)
            print(f'tour_manager: could not write the log on Ctrl+C: {error}')
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
