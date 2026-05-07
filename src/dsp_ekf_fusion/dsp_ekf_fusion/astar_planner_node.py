#!/usr/bin/env python3

from __future__ import annotations

import heapq
import math
from dataclasses import dataclass

import numpy as np

import rclpy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.node import Node


@dataclass(frozen=True)
class GridPoint:
    row: int
    col: int


class AStarPlannerNode(Node):
    def __init__(self) -> None:
        super().__init__('astar_planner_node')

        self.declare_parameter('grid_topic', '/occupancy_grid_inflated')
        self.declare_parameter('start_topic', '/ekf_pose')
        self.declare_parameter('goal_topic', '/goal_pose')
        self.declare_parameter('path_topic', '/planned_path')
        # Only replan when robot moves at least this far from the previous replan start
        self.declare_parameter('replan_distance_threshold', 0.30)
        # Force immediate replan when robot deviates this far from the current path
        self.declare_parameter('path_deviation_threshold', 0.35)

        self._grid_msg: OccupancyGrid | None = None
        self._grid_data: np.ndarray | None = None
        self._start_pose: PoseWithCovarianceStamped | None = None
        self._goal_pose: PoseStamped | None = None
        self._current_path: Path | None = None
        self._last_replan_x: float = float('nan')
        self._last_replan_y: float = float('nan')

        self._publisher = self.create_publisher(Path, self.get_parameter('path_topic').value, 10)

        self.create_subscription(OccupancyGrid, self.get_parameter('grid_topic').value, self.grid_callback, 10)
        self.create_subscription(PoseWithCovarianceStamped, self.get_parameter('start_topic').value, self.start_callback, 10)
        self.create_subscription(PoseStamped, self.get_parameter('goal_topic').value, self.goal_callback, 10)

        self.get_logger().info('astar_planner_node started.')

    def grid_callback(self, msg: OccupancyGrid) -> None:
        self._grid_msg = msg
        self._grid_data = np.array(msg.data, dtype=np.int16).reshape((msg.info.height, msg.info.width))
        self._try_plan()

    def start_callback(self, msg: PoseWithCovarianceStamped) -> None:
        self._start_pose = msg
        if self._goal_pose is None:
            return
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y

        # Immediate replan if robot has deviated too far from the current path
        if self._current_path is not None:
            deviation = self._distance_to_path(x, y, self._current_path)
            dev_threshold = float(self.get_parameter('path_deviation_threshold').value)
            if deviation > dev_threshold:
                self.get_logger().info(
                    f'Path deviation {deviation:.2f} m > {dev_threshold:.2f} m — forcing replan.',
                    throttle_duration_sec=1.0,
                )
                self._last_replan_x = float('nan')
                self._try_plan()
                return

        threshold = float(self.get_parameter('replan_distance_threshold').value)
        dist = math.hypot(x - self._last_replan_x, y - self._last_replan_y)
        if not math.isnan(self._last_replan_x) and dist < threshold:
            return  # robot hasn't moved enough — skip replan
        self._try_plan()

    def goal_callback(self, msg: PoseStamped) -> None:
        self.get_logger().info('Received goal pose — forcing replan.')
        self._goal_pose = msg
        self._last_replan_x = float('nan')  # force immediate replan
        self._try_plan()

    def _try_plan(self) -> None:
        if self._grid_msg is None or self._start_pose is None or self._goal_pose is None:
            return

        path = self._plan_path(self._grid_msg, self._start_pose, self._goal_pose)
        if path is not None:
            self.get_logger().info('Path planned successfully')
            self._current_path = path
            self._publisher.publish(path)
            self._last_replan_x = self._start_pose.pose.pose.position.x
            self._last_replan_y = self._start_pose.pose.pose.position.y
        else:
            self.get_logger().warn('Failed to plan path', throttle_duration_sec=2.0)

    def _plan_path(
        self,
        grid_msg: OccupancyGrid,
        start_pose: PoseWithCovarianceStamped,
        goal_pose: PoseStamped,
    ) -> Path | None:
        width = int(grid_msg.info.width)
        height = int(grid_msg.info.height)
        if width <= 0 or height <= 0:
            return None

        data = self._grid_data if self._grid_data is not None else \
            np.array(grid_msg.data, dtype=np.int16).reshape((height, width))

        start = self._world_to_grid(start_pose.pose.pose.position.x, start_pose.pose.pose.position.y, grid_msg)
        goal = self._world_to_grid(goal_pose.pose.position.x, goal_pose.pose.position.y, grid_msg)
        if start is None or goal is None:
            return None

        # Snap start/goal to nearest free cell if they land in an inflated zone
        if not self._is_free(data, start):
            start = self._nearest_free_cell(data, start)
            if start is None:
                self.get_logger().warn('Start cell blocked and no free neighbor found.')
                return None

        if not self._is_free(data, goal):
            goal = self._nearest_free_cell(data, goal)
            if goal is None:
                self.get_logger().warn('Goal cell blocked and no free neighbor found.')
                return None

        came_from: dict[GridPoint, GridPoint] = {}
        g_score: dict[GridPoint, float] = {start: 0.0}
        open_set: list[tuple[float, int, GridPoint]] = []
        counter = 0
        heapq.heappush(open_set, (0.0, counter, start))
        closed: set[GridPoint] = set()

        while open_set:
            _, _, current = heapq.heappop(open_set)
            if current in closed:
                continue
            if current == goal:
                return self._build_path(came_from, current, grid_msg)
            closed.add(current)

            for neighbor, step_cost in self._neighbors(current):
                if neighbor in closed:
                    continue
                if not self._is_free(data, neighbor):
                    continue
                if not self._can_move_diagonal(data, current, neighbor):
                    continue
                tentative_g = g_score[current] + step_cost
                if tentative_g < g_score.get(neighbor, float('inf')):
                    came_from[neighbor] = current
                    g_score[neighbor] = tentative_g
                    counter += 1
                    priority = tentative_g + self._heuristic(neighbor, goal)
                    heapq.heappush(open_set, (priority, counter, neighbor))

        return None

    def _nearest_free_cell(self, data: np.ndarray, cell: GridPoint) -> GridPoint | None:
        """BFS outward from cell until a free cell is found."""
        for radius in range(1, 30):
            for dr in range(-radius, radius + 1):
                for dc in range(-radius, radius + 1):
                    if abs(dr) != radius and abs(dc) != radius:
                        continue
                    candidate = GridPoint(cell.row + dr, cell.col + dc)
                    if self._is_free(data, candidate):
                        return candidate
        return None

    def _build_path(self, came_from: dict[GridPoint, GridPoint], current: GridPoint, grid_msg: OccupancyGrid) -> Path:
        cells = [current]
        while current in came_from:
            current = came_from[current]
            cells.append(current)
        cells.reverse()
        cells = self._line_of_sight_smooth(cells, grid_msg)

        path = Path()
        path.header = grid_msg.header
        path.header.frame_id = grid_msg.header.frame_id or 'map'
        for cell in cells:
            pose = PoseStamped()
            pose.header = path.header
            pose.pose.orientation.w = 1.0
            pose.pose.position.x, pose.pose.position.y = self._grid_to_world(cell, grid_msg)
            path.poses.append(pose)
        return path

    def _line_of_sight_smooth(self, cells: list[GridPoint], grid_msg: OccupancyGrid) -> list[GridPoint]:
        if len(cells) <= 2:
            return cells
        data = np.array(grid_msg.data, dtype=np.int16).reshape((grid_msg.info.height, grid_msg.info.width))
        result = [cells[0]]
        anchor = 0
        for idx in range(2, len(cells)):
            if not self._has_line_of_sight(cells[anchor], cells[idx], data):
                result.append(cells[idx - 1])
                anchor = idx - 1
        result.append(cells[-1])
        return result

    def _has_line_of_sight(self, a: GridPoint, b: GridPoint, data: np.ndarray) -> bool:
        for cell in self._bresenham(a, b):
            if not self._is_free(data, cell):
                return False
        return True

    def _bresenham(self, a: GridPoint, b: GridPoint) -> list[GridPoint]:
        x0, y0 = a.col, a.row
        x1, y1 = b.col, b.row
        points: list[GridPoint] = []
        dx = abs(x1 - x0)
        dy = -abs(y1 - y0)
        sx = 1 if x0 < x1 else -1
        sy = 1 if y0 < y1 else -1
        err = dx + dy
        x, y = x0, y0
        while True:
            points.append(GridPoint(y, x))
            if x == x1 and y == y1:
                break
            e2 = 2 * err
            if e2 >= dy:
                err += dy
                x += sx
            if e2 <= dx:
                err += dx
                y += sy
        return points

    def _neighbors(self, current: GridPoint) -> list[tuple[GridPoint, float]]:
        offsets = [
            (-1, 0, 1.0), (1, 0, 1.0), (0, -1, 1.0), (0, 1, 1.0),
            (-1, -1, math.sqrt(2.0)), (-1, 1, math.sqrt(2.0)),
            (1, -1, math.sqrt(2.0)), (1, 1, math.sqrt(2.0)),
        ]
        return [(GridPoint(current.row + dr, current.col + dc), cost) for dr, dc, cost in offsets]

    def _can_move_diagonal(self, data: np.ndarray, current: GridPoint, neighbor: GridPoint) -> bool:
        dr = neighbor.row - current.row
        dc = neighbor.col - current.col
        if abs(dr) != 1 or abs(dc) != 1:
            return True
        check_a = GridPoint(current.row, current.col + dc)
        check_b = GridPoint(current.row + dr, current.col)
        return self._is_free(data, check_a) and self._is_free(data, check_b)

    def _heuristic(self, a: GridPoint, b: GridPoint) -> float:
        return math.hypot(a.row - b.row, a.col - b.col)

    def _is_free(self, data: np.ndarray, cell: GridPoint) -> bool:
        if cell.row < 0 or cell.col < 0 or cell.row >= data.shape[0] or cell.col >= data.shape[1]:
            return False
        return int(data[cell.row, cell.col]) < 50  # 0=free, -1=unknown allowed; >=50 blocked

    def _world_to_grid(self, x: float, y: float, grid_msg: OccupancyGrid) -> GridPoint | None:
        origin = grid_msg.info.origin.position
        resolution = float(grid_msg.info.resolution)
        if resolution <= 0.0:
            return None
        col = int(math.floor((x - origin.x) / resolution))
        row = int(math.floor((y - origin.y) / resolution))
        if row < 0 or col < 0 or row >= grid_msg.info.height or col >= grid_msg.info.width:
            return None
        return GridPoint(row, col)

    def _grid_to_world(self, cell: GridPoint, grid_msg: OccupancyGrid) -> tuple[float, float]:
        origin = grid_msg.info.origin.position
        resolution = float(grid_msg.info.resolution)
        return origin.x + (cell.col + 0.5) * resolution, origin.y + (cell.row + 0.5) * resolution

    def _distance_to_path(self, x: float, y: float, path: Path) -> float:
        """Return the distance from (x, y) to the nearest waypoint on the path."""
        min_dist = float('inf')
        for pose in path.poses:
            d = math.hypot(float(pose.pose.position.x) - x, float(pose.pose.position.y) - y)
            if d < min_dist:
                min_dist = d
        return min_dist


def main(args=None) -> None:
    rclpy.init(args=args)
    node = AStarPlannerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
