"""
Odometry heading correction for the Gazebo simulation (B5).

The simulated Create 3 builds odometry from its wheels only, and it
over-counts every turn in place by a few percent (measured with
tools/check_odom_drift.py: a factor of 1.063; the undock turn of 172 deg
read as 184 deg). That error never shrinks: after one undock turn the heading is 12 deg
off and every meter driven lands 0.2 m to the side. The real Create 3 fuses a
gyro, so its heading does not drift like that.

This node republishes odometry with each heading change divided by
``yaw_scale`` and the forward distance laid out along the corrected heading:

    /odom  ->  odom_corrector  ->  /odom_corrected

In simulation the controller, the occupancy mapper and the tour manager read
/odom_corrected (tour_sim.launch.py sets their ``odom_topic``). The real robot
does not run this node. ``yaw_scale: 1.0`` passes odometry through unchanged.
Measure the scale with ``python3 tools/check_odom_drift.py`` (it prints a
suggested value after the robot has turned).
"""

import math

from nav_msgs.msg import Odometry
from project1_reactive.geometry import HeadingCorrector, yaw_from_quaternion
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data


class OdomCorrector(Node):
    """Republish /odom with the corrected heading on /odom_corrected."""

    def __init__(self):
        """Read parameters and connect the topics."""
        super().__init__('odom_corrector')
        self.declare_parameter('yaw_scale', 1.0)
        self.declare_parameter('input_topic', 'odom')
        self.declare_parameter('output_topic', 'odom_corrected')
        scale = float(self.get_parameter('yaw_scale').value)
        self.core = HeadingCorrector(scale)
        self.pub = self.create_publisher(
            Odometry, self.get_parameter('output_topic').value, qos_profile_sensor_data)
        self.create_subscription(Odometry, self.get_parameter('input_topic').value,
                                 self.on_odom, qos_profile_sensor_data)
        self.get_logger().info(f'Odometry heading correction: yaw_scale {scale:g}')

    def on_odom(self, msg):
        """Correct one odometry message and republish it."""
        p = msg.pose.pose
        q = p.orientation
        x, y, yaw = self.core.update(p.position.x, p.position.y,
                                     yaw_from_quaternion(q.x, q.y, q.z, q.w))
        out = msg
        out.pose.pose.position.x = x
        out.pose.pose.position.y = y
        out.pose.pose.orientation.x = 0.0
        out.pose.pose.orientation.y = 0.0
        out.pose.pose.orientation.z = math.sin(yaw / 2.0)
        out.pose.pose.orientation.w = math.cos(yaw / 2.0)
        out.twist.twist.angular.z = msg.twist.twist.angular.z / self.core.yaw_scale
        self.pub.publish(out)


def main(args=None):
    """Run the node until Ctrl+C."""
    rclpy.init(args=args)
    node = OdomCorrector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
