"""
Perception: turn a raw lidar scan into what the behaviors need to know.

The behaviors never look at the scan directly. Instead, ``ObstacleDetector``
summarizes it as two numbers: the clearance to the nearest obstacle in the
front-left sector and in the front-right sector (``FrontObstacles``).
"""

from dataclasses import dataclass
import math

from project1_reactive.geometry import FEET_TO_METERS, LidarMount


@dataclass
class FrontObstacles:
    """
    Nearest obstacles in front of the robot.

    Clearances are measured from the robot's body (its center distance minus
    its radius), in meters. ``math.inf`` means nothing was seen on that side.
    """

    left: float = math.inf
    right: float = math.inf

    def nearest(self):
        """Return the smaller of the two clearances."""
        return min(self.left, self.right)


class ObstacleDetector:
    """
    Find obstacles in the two front sectors of a laser scan.

    The front of the robot is split into a left sector (0 to +half_angle)
    and a right sector (0 to -half_angle). A narrow center band belongs to
    both sectors, so an obstacle dead ahead counts on both sides.
    """

    def __init__(self, mount, robot_radius=0.17, front_half_angle=math.radians(60.0),
                 center_band=math.radians(5.0), threshold=FEET_TO_METERS,
                 symmetry_tolerance=0.05):
        """Configure the sectors (radians) and the distance thresholds (meters)."""
        self.mount = mount if mount is not None else LidarMount()
        self.robot_radius = robot_radius
        self.front_half_angle = front_half_angle
        self.center_band = center_band
        self.threshold = threshold
        self.symmetry_tolerance = symmetry_tolerance

    def detect(self, angle_min, angle_increment, ranges, range_min, range_max):
        """Return the ``FrontObstacles`` seen in one scan."""
        result = FrontObstacles()
        for i, scan_range in enumerate(ranges):
            if not math.isfinite(scan_range) or not range_min <= scan_range <= range_max:
                continue
            scan_angle = angle_min + i * angle_increment
            x, y = self.mount.to_robot_frame(scan_angle, scan_range)
            if x <= 0.0:
                continue                      # beside or behind the robot
            bearing = math.atan2(y, x)
            if abs(bearing) > self.front_half_angle:
                continue                      # outside the front arc
            clearance = math.hypot(x, y) - self.robot_radius
            if bearing >= -self.center_band:
                result.left = min(result.left, clearance)
            if bearing <= self.center_band:
                result.right = min(result.right, clearance)
        return result

    def is_near(self, clearance):
        """Return True if a clearance is within the obstacle threshold (1 ft)."""
        return clearance <= self.threshold

    def is_symmetric(self, obstacles):
        """Return True for obstacles close on BOTH sides at roughly equal distance."""
        return (self.is_near(obstacles.left) and self.is_near(obstacles.right)
                and abs(obstacles.left - obstacles.right) <= self.symmetry_tolerance)

    def is_asymmetric(self, obstacles):
        """Return True if something is within 1 ft in front but not symmetric."""
        return self.is_near(obstacles.nearest()) and not self.is_symmetric(obstacles)
