#!/usr/bin/env python3

from __future__ import annotations

import math

import numpy as np
from scipy.ndimage import distance_transform_edt

import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node


class OccupancyGridNode(Node):
    def __init__(self) -> None:
        super().__init__('occupancy_grid_node')

        self.declare_parameter('map_topic', '/map')
        self.declare_parameter('inflated_topic', '/occupancy_grid_inflated')
        self.declare_parameter('inflation_radius_m', 0.25)

        self._publisher = self.create_publisher(
            OccupancyGrid,
            self.get_parameter('inflated_topic').value,
            10,
        )
        self.create_subscription(
            OccupancyGrid,
            self.get_parameter('map_topic').value,
            self.map_callback,
            10,
        )

        self.get_logger().info('occupancy_grid_node started.')

    def map_callback(self, msg: OccupancyGrid) -> None:
        self._publisher.publish(self._inflate_map(msg))

    def _inflate_map(self, msg: OccupancyGrid) -> OccupancyGrid:
        width = int(msg.info.width)
        height = int(msg.info.height)
        resolution = float(msg.info.resolution)
        if width <= 0 or height <= 0 or resolution <= 0.0:
            return msg

        raw = np.array(msg.data, dtype=np.int16).reshape((height, width))
        occupied = raw >= 50
        unknown = raw < 0

        radius_m = float(self.get_parameter('inflation_radius_m').value)
        radius_cells = max(1, int(math.ceil(radius_m / resolution)))

        # Distance (in cells) from each free cell to nearest occupied cell
        dist_cells = distance_transform_edt(~occupied).astype(float)

        # Gradient cost: 100 at obstacle, linear decay to 50 at radius edge, 0 beyond
        with np.errstate(invalid='ignore'):
            cost_map = np.where(
                occupied,
                100,
                np.where(
                    dist_cells < radius_cells,
                    np.clip((100 - 50 * dist_cells / radius_cells).astype(int), 50, 99),
                    0,
                ),
            ).astype(np.int16)

        # Mark unknown cells as -1
        cost_map[unknown] = -1

        result = OccupancyGrid()
        result.header = msg.header
        result.info = msg.info
        result.data = cost_map.reshape(-1).tolist()
        return result


def main(args=None) -> None:
    rclpy.init(args=args)
    node = OccupancyGridNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()