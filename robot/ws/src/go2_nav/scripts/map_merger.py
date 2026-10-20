#!/usr/bin/env python3

import math
from typing import NamedTuple

from nav_msgs.msg import OccupancyGrid
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
import tf2_ros

UNKNOWN = -1

MAP_QOS = QoSProfile(
    depth=1,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
)


class PlacedGrid(NamedTuple):
    cells: np.ndarray
    resolution: float
    x: float
    y: float
    yaw: float


class MergedGrid(NamedTuple):
    cells: np.ndarray
    x: float
    y: float


def yaw_of(quaternion):
    return math.atan2(
        2.0 * (quaternion.w * quaternion.z + quaternion.x * quaternion.y),
        1.0 - 2.0 * (quaternion.y ** 2 + quaternion.z ** 2))


def known_cells_in_world(grid):
    rows, columns = np.nonzero(grid.cells != UNKNOWN)
    local_x = (columns + 0.5) * grid.resolution
    local_y = (rows + 0.5) * grid.resolution
    cos, sin = math.cos(grid.yaw), math.sin(grid.yaw)
    world_x = grid.x + cos * local_x - sin * local_y
    world_y = grid.y + sin * local_x + cos * local_y
    return world_x, world_y, grid.cells[rows, columns]


def merge_grids(grids, resolution):
    known_cells = [known_cells_in_world(grid) for grid in grids]
    if not known_cells:
        return None
    world_x = np.concatenate([x for x, _, _ in known_cells])
    world_y = np.concatenate([y for _, y, _ in known_cells])
    values = np.concatenate([value for _, _, value in known_cells])
    if values.size == 0:
        return None

    origin_x = math.floor(world_x.min() / resolution) * resolution
    origin_y = math.floor(world_y.min() / resolution) * resolution
    columns = np.floor((world_x - origin_x) / resolution).astype(int)
    rows = np.floor((world_y - origin_y) / resolution).astype(int)

    cells = np.full((rows.max() + 1, columns.max() + 1), UNKNOWN, dtype=np.int8)
    np.maximum.at(cells, (rows, columns), values)
    return MergedGrid(cells, origin_x, origin_y)


def same_grid(first, second):
    if first is None or second is None:
        return False
    return (first.x, first.y) == (second.x, second.y) and np.array_equal(
        first.cells, second.cells)


class MapMerger(Node):

    def __init__(self):
        super().__init__("map_merger")
        robots = self.declare_parameter("robots", "").value
        self._merged_frame = self.declare_parameter("merged_frame", "map").value
        publish_period = self.declare_parameter("publish_period", 1.0).value
        self._latest_maps = {}
        self._last_published = None
        self._tf_buffer = tf2_ros.Buffer()
        self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, self)
        self._publisher = self.create_publisher(OccupancyGrid, "/map", MAP_QOS)
        for robot in (robot for robot in robots.split(",") if robot):
            self.create_subscription(
                OccupancyGrid, f"/{robot}/map",
                lambda grid, robot=robot: self._store(robot, grid), MAP_QOS)
        self.create_timer(publish_period, self._publish_merged_map)

    def _store(self, robot, grid):
        self._latest_maps[robot] = grid

    def _place(self, grid):
        try:
            frame = self._tf_buffer.lookup_transform(
                self._merged_frame, grid.header.frame_id, Time()).transform
        except tf2_ros.TransformException:
            return None
        frame_yaw = yaw_of(frame.rotation)
        cos, sin = math.cos(frame_yaw), math.sin(frame_yaw)
        origin = grid.info.origin
        return PlacedGrid(
            cells=np.array(grid.data, dtype=np.int8).reshape(
                grid.info.height, grid.info.width),
            resolution=grid.info.resolution,
            x=frame.translation.x + cos * origin.position.x - sin * origin.position.y,
            y=frame.translation.y + sin * origin.position.x + cos * origin.position.y,
            yaw=frame_yaw + yaw_of(origin.orientation),
        )

    def _publish_merged_map(self):
        placed = [self._place(grid) for grid in self._latest_maps.values()]
        placed = [grid for grid in placed if grid is not None]
        if not placed:
            return
        resolution = min(grid.resolution for grid in placed)
        merged = merge_grids(placed, resolution)
        if merged is None or same_grid(merged, self._last_published):
            return
        self._last_published = merged

        message = OccupancyGrid()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = self._merged_frame
        message.info.map_load_time = message.header.stamp
        message.info.resolution = resolution
        message.info.height, message.info.width = merged.cells.shape
        message.info.origin.position.x = merged.x
        message.info.origin.position.y = merged.y
        message.info.origin.orientation.w = 1.0
        message.data = merged.cells.ravel().tolist()
        self._publisher.publish(message)


def main():
    rclpy.init()
    try:
        rclpy.spin(MapMerger())
    except KeyboardInterrupt:
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
