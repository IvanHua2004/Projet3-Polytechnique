#!/usr/bin/env python3
"""Detect predefined objects of interest from the camera and publish them in map frame."""

import time

from go2_bringup.semantic_detector import (
    DEFAULT_HORIZONTAL_FOV,
    DEFAULT_MERGE_RADIUS_M,
    DEFAULT_MIN_OBSERVATIONS,
    process_camera_frame,
    SemanticTracker,
    yaw_from_quaternion,
)
from go2_msgs.msg import SemanticObject, SemanticObjectArray
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image, LaserScan
import tf2_ros


class SemanticDetectorNode(Node):
    """Subscribe to rgb_image and scan, and publish semantic_objects in map frame."""

    def __init__(self) -> None:
        super().__init__("semantic_detector_node")
        self.declare_parameter("robot_id", "go2_1")
        self.declare_parameter("map_frame", "map")
        self.declare_parameter("camera_frame", "camera_link")
        self.declare_parameter("horizontal_fov", DEFAULT_HORIZONTAL_FOV)
        self.declare_parameter("merge_radius", DEFAULT_MERGE_RADIUS_M)
        self.declare_parameter("min_observations", DEFAULT_MIN_OBSERVATIONS)
        self.declare_parameter("process_interval_sec", 0.4)

        robot_id = self.get_parameter("robot_id").value
        self._map_frame = self.get_parameter("map_frame").value
        self._camera_frame = self.get_parameter("camera_frame").value
        self._fov = float(self.get_parameter("horizontal_fov").value)
        self._interval = float(self.get_parameter("process_interval_sec").value)

        self._tracker = SemanticTracker(
            robot_id=robot_id,
            merge_radius=float(self.get_parameter("merge_radius").value),
            min_observations=int(self.get_parameter("min_observations").value),
        )
        self._latest_scan = None
        self._last_processed = 0.0
        self._last_published_count = -1

        self._tf_buffer = tf2_ros.Buffer()
        self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self)

        latched_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self._publisher = self.create_publisher(
            SemanticObjectArray,
            "semantic_objects",
            latched_qos,
        )
        self.create_subscription(LaserScan, "scan", self._on_scan, 10)
        self.create_subscription(Image, "rgb_image", self._on_image, 5)
        self.create_timer(1.0, self._publish_current)

    def _on_scan(self, msg: LaserScan) -> None:
        self._latest_scan = msg

    def _on_image(self, msg: Image) -> None:
        now = time.monotonic()
        if now - self._last_processed < self._interval:
            return
        if self._latest_scan is None:
            return
        self._last_processed = now

        try:
            transform = self._tf_buffer.lookup_transform(
                self._map_frame,
                self._camera_frame,
                rclpy.time.Time(),
                timeout=Duration(seconds=0.1),
            )
        except Exception:
            return

        trans = transform.transform.translation
        rot = transform.transform.rotation
        cam_yaw = yaw_from_quaternion(rot.x, rot.y, rot.z, rot.w)
        scan = self._latest_scan

        confirmed = process_camera_frame(
            data=bytes(msg.data),
            width=msg.width,
            height=msg.height,
            encoding=msg.encoding,
            cam_x=trans.x,
            cam_y=trans.y,
            cam_yaw=cam_yaw,
            scan_ranges=scan.ranges,
            angle_min=scan.angle_min,
            angle_increment=scan.angle_increment,
            range_min=scan.range_min,
            range_max=scan.range_max,
            tracker=self._tracker,
            horizontal_fov=self._fov,
        )
        if len(confirmed) != self._last_published_count:
            self._publish_objects(confirmed)

    def _publish_current(self) -> None:
        self._publish_objects(self._tracker.confirmed())

    def _publish_objects(self, confirmed) -> None:
        out = SemanticObjectArray()
        for obj in confirmed:
            item = SemanticObject()
            item.id = obj.object_id
            item.category = obj.category
            item.x = float(obj.x)
            item.y = float(obj.y)
            item.confidence = float(obj.confidence)
            item.detected_by = obj.detected_by
            out.objects.append(item)
        self._publisher.publish(out)
        self._last_published_count = len(confirmed)


def main(args=None) -> None:
    """Run the semantic object detector node."""
    rclpy.init(args=args)
    node = SemanticDetectorNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
