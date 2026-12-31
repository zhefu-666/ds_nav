#!/usr/bin/env python3
"""Render ground-relative height from the registered cloud for local RViz."""

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import PointCloud2, PointField
from sensor_msgs_py import point_cloud2


FIELDS = [
    PointField(name=name, offset=4 * index, datatype=PointField.FLOAT32, count=1)
    for index, name in enumerate(("x", "y", "z", "intensity"))
]
GRID_SIZE = 0.4
MAX_HEIGHT_DIFFERENCE = 1.5


def color_by_ground_height(cloud):
    points = point_cloud2.read_points(cloud, field_names=("x", "y", "z"))
    xyz = np.column_stack((points["x"], points["y"], points["z"]))
    xyz = xyz[np.isfinite(xyz).all(axis=1)]

    # Estimate the ground from the lower quartile of each cell's 3x3 neighborhood.
    cells = np.floor(xyz[:, :2] / GRID_SIZE + 0.5).astype(np.int64)
    cell_heights = {}
    for (x, y), z in zip(cells, xyz[:, 2]):
        cell_heights.setdefault((x, y), []).append(z)

    ground = {}
    for x, y in cell_heights:
        neighbors = sorted(
            z
            for dx in (-1, 0, 1)
            for dy in (-1, 0, 1)
            for z in cell_heights.get((x + dx, y + dy), ())
        )
        ground[x, y] = neighbors[len(neighbors) // 4]

    ground_z = np.fromiter(
        (ground[x, y] for x, y in cells), dtype=np.float32, count=len(cells)
    )
    height_difference = np.abs(xyz[:, 2] - ground_z)
    visible = height_difference < MAX_HEIGHT_DIFFERENCE
    colored = np.column_stack((xyz[visible], height_difference[visible]))
    return point_cloud2.create_cloud(cloud.header, FIELDS, colored)


class LocalTerrainView(Node):
    def __init__(self):
        super().__init__("local_terrain_view")
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.terrain = self.create_publisher(PointCloud2, "/ds_nav/local_terrain_view", qos)
        self.create_subscription(PointCloud2, "/cloud_registered", self.show_cloud, qos)

    def show_cloud(self, cloud):
        if self.terrain.get_subscription_count():
            self.terrain.publish(color_by_ground_height(cloud))


def main():
    rclpy.init()
    node = LocalTerrainView()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
