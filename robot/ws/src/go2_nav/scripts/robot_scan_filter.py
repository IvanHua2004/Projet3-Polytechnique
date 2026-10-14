#!/usr/bin/env python3
"""Split the scan in two around the other robots, from their TF positions.

Each other robot is a disc of safety_radius: its body plus a safety margin.

scan_slam, for SLAM: beams ending in a disc read as no return. slam_toolbox
keeps every scan in its map, so a robot seen standing somewhere would stay
there as an obstacle after it left.

scan_nav, for Nav2: every beam crossing a disc stops at its edge. The lidar
barely sees a Go2, whose body sits mostly under the scan's height band, so the
disc is what makes the robots avoid each other and stop short of each other.
"""

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
import tf2_ros


def _beams(ranges, angle_min, angle_increment):
    for index, distance in enumerate(ranges):
        angle = angle_min + index * angle_increment
        yield index, distance, math.cos(angle), math.sin(angle)


def mask_ranges(ranges, angle_min, angle_increment, centres, radius):
    """Return ranges with every beam ending within radius of a centre as inf."""
    masked = list(ranges)
    for index, distance, cos, sin in _beams(ranges, angle_min, angle_increment):
        if math.isfinite(distance) and any(
                math.hypot(distance * cos - cx, distance * sin - cy) <= radius
                for cx, cy in centres):
            masked[index] = math.inf
    return masked


def paint_ranges(ranges, angle_min, angle_increment, centres, radius, range_min):
    """Return ranges with every beam crossing a disc cut where it enters it."""
    painted = list(ranges)
    for index, distance, cos, sin in _beams(ranges, angle_min, angle_increment):
        for cx, cy in centres:
            along = cx * cos + cy * sin  # closest approach to the centre
            gap_squared = cx * cx + cy * cy - along * along
            if along <= 0 or gap_squared > radius * radius:
                continue
            entry = along - math.sqrt(radius * radius - gap_squared)
            painted[index] = min(painted[index], max(entry, range_min))
    return painted


class RobotScanFilter(Node):
    """Publish scan_slam and scan_nav from scan."""

    def __init__(self):
        super().__init__("robot_scan_filter")
        robots = self.declare_parameter("other_robots", "").value
        self._other_robots = [robot for robot in robots.split(",") if robot]
        self._radius = self.declare_parameter("safety_radius", 0.7).value
        self._tf_buffer = tf2_ros.Buffer()
        self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self)
        self._slam_publisher = self.create_publisher(
            LaserScan, "scan_slam", qos_profile_sensor_data)
        self._nav_publisher = self.create_publisher(
            LaserScan, "scan_nav", qos_profile_sensor_data)
        self.create_subscription(
            LaserScan, "scan", self._on_scan, qos_profile_sensor_data)

    def _on_scan(self, scan):
        centres = []
        for robot in self._other_robots:
            try:
                position = self._tf_buffer.lookup_transform(
                    scan.header.frame_id, f"{robot}/base_footprint",
                    Time()).transform.translation
            except tf2_ros.TransformException:
                continue  # Not up yet: nothing to mask.
            centres.append((position.x, position.y))
        ranges = scan.ranges
        scan.ranges = mask_ranges(
            ranges, scan.angle_min, scan.angle_increment, centres, self._radius)
        self._slam_publisher.publish(scan)
        scan.ranges = paint_ranges(
            ranges, scan.angle_min, scan.angle_increment, centres, self._radius,
            scan.range_min)
        self._nav_publisher.publish(scan)


def main():
    """Run the filter until shutdown."""
    rclpy.init()
    try:
        rclpy.spin(RobotScanFilter())
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
