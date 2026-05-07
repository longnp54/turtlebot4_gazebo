#!/usr/bin/env python3

from __future__ import annotations

import math

import numpy as np

import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node


class OccupancyGridNode(Node):
    def __init__(self) -> None:
        super().__init__('occupancy_grid_node')

        self.declare_parameter('map_topic', '/map')
        self.declare_parameter('inflated_topic', '/occupancy_grid_inflated')
        self.declare_parameter('inflation_radius_m', 0.05)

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

        inflated = occupied.copy()
        occupied_cells = np.argwhere(occupied)
        for row, col in occupied_cells:
            row_min = max(0, row - radius_cells)
            row_max = min(height - 1, row + radius_cells)
            col_min = max(0, col - radius_cells)
            col_max = min(width - 1, col + radius_cells)
            for r in range(row_min, row_max + 1):
                for c in range(col_min, col_max + 1):
                    if (r - row) ** 2 + (c - col) ** 2 <= radius_cells ** 2:
                        inflated[r, c] = True

        result = OccupancyGrid()
        result.header = msg.header
        result.info = msg.info
        result.data = []
        flat_unknown = unknown.reshape(-1)
        flat_inflated = inflated.reshape(-1)
        for idx in range(height * width):
            if flat_unknown[idx]:
                result.data.append(-1)
            elif flat_inflated[idx]:
                result.data.append(100)
            else:
                result.data.append(0)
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