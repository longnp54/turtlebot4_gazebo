#!/usr/bin/env python3

from __future__ import annotations

import math

import numpy as np

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist, TwistStamped
from nav_msgs.msg import OccupancyGrid, Path
from rclpy.node import Node
from scipy.ndimage import distance_transform_edt
from std_msgs.msg import Float32MultiArray

from dsp_ekf_fusion.fuzzy_weights import infer as fuzzy_infer


class DWAPlannerNode(Node):
    def __init__(self) -> None:
        super().__init__('dwa_planner_node')

        self.declare_parameter('path_topic', '/planned_path')
        self.declare_parameter('pose_topic', '/ekf_pose')
        self.declare_parameter('grid_topic', '/occupancy_grid_inflated')
        self.declare_parameter('cmd_topic', '/cmd_vel')
        self.declare_parameter('control_rate_hz', 10.0)
        self.declare_parameter('lookahead_distance', 0.50)
        self.declare_parameter('goal_tolerance', 0.05)
        # Final approach: gần đích thì DWA (v nhỏ nhất 0.2 m/s, horizon 2 s -> 0.4 m)
        # luôn vượt quá đích nên chọn v=0 và đứng im. Trong bán kính này dùng
        # bộ điều khiển P: xoay về đích rồi tiến chậm.
        self.declare_parameter('final_approach_radius', 0.40)
        self.declare_parameter('final_approach_v_max', 0.15)
        self.declare_parameter('final_approach_v_min', 0.03)
        self.declare_parameter('final_approach_heading_deg', 15.0)
        # Trong bán kính này không xoay tại chỗ nữa, chỉ tiến/lùi + lái nhẹ
        self.declare_parameter('final_approach_close_radius', 0.15)
        self.declare_parameter('v_max', 1.0)
        self.declare_parameter('w_max', 2.0)
        self.declare_parameter('trajectory_horizon', 2.0)
        self.declare_parameter('collision_horizon', 1)
        self.declare_parameter('trajectory_dt', 0.1)
        self.declare_parameter('treat_unknown_as_free', True)
        self.declare_parameter('use_stamped_vel', True)
        # With gradient inflation (100=wall, 50=edge of radius), 70 ≈ blocks within
        # 60% of inflation_radius (~0.15 m for 0.25 m radius) — fits robot footprint.
        self.declare_parameter('collision_cost_threshold', 70)
        # If heading error to target > this threshold, gate v_max to 0 (rotate-only)
        self.declare_parameter('align_heading_threshold_deg', 25.0)
        # ---- Hàm chấm điểm G(v,w) = a*head + b*dist_sta + g*vel + lambda*dist_dyna
        #      (a, b, g) do bộ điều khiển mờ Mamdani quyết định mỗi chu kỳ.
        self.declare_parameter('use_fuzzy_weights', True)
        self.declare_parameter('dwa_lambda', 0.3)
        # Khoảng cách chuẩn hoá cho d_goal_norm (m) và độ thông thoáng tham chiếu (m)
        self.declare_parameter('fuzzy_goal_norm_dist', 10.0)
        self.declare_parameter('clearance_ref', 1.0)
        # Ô có giá trị >= ngưỡng này trên grid inflate được coi là vật cản thật (tường)
        self.declare_parameter('obstacle_cell_value', 100)
        self.declare_parameter('weights_topic', '/dwa_weights')

        self._path: Path | None = None
        self._pose: PoseWithCovarianceStamped | None = None
        self._grid: OccupancyGrid | None = None
        # Trường khoảng cách (m) tới vật cản tĩnh / động, tính lại mỗi lần grid cập nhật
        self._static_dist: np.ndarray | None = None
        self._dyn_dist: np.ndarray | None = None
        self._prev_occ: np.ndarray | None = None
        self._prev_data: np.ndarray | None = None
        self._prev_grid_key = None
        # Trọng số hiện tại (alpha, beta, gamma) - mặc định ô Medium/Medium
        self._weights = (0.3, 0.4, 0.3)
        self._weights_pub = self.create_publisher(
            Float32MultiArray, self.get_parameter('weights_topic').value, 10)

        cmd_topic = self.get_parameter('cmd_topic').value
        self._use_stamped = bool(self.get_parameter('use_stamped_vel').value)
        if self._use_stamped:
            self._cmd_publisher = self.create_publisher(TwistStamped, cmd_topic, 10)
        else:
            self._cmd_publisher = self.create_publisher(Twist, cmd_topic, 10)

        self.create_subscription(Path, self.get_parameter('path_topic').value, self.path_callback, 10)
        self.create_subscription(PoseWithCovarianceStamped, self.get_parameter('pose_topic').value, self.pose_callback, 10)
        self.create_subscription(OccupancyGrid, self.get_parameter('grid_topic').value, self.grid_callback, 10)

        timer_period = 1.0 / float(self.get_parameter('control_rate_hz').value)
        self.create_timer(timer_period, self.control_loop)
        self.get_logger().info('dwa_planner_node started.')

    def path_callback(self, msg: Path) -> None:
        self.get_logger().info('Received planned path')
        self._path = msg

    def pose_callback(self, msg: PoseWithCovarianceStamped) -> None:
        self._pose = msg

    def grid_callback(self, msg: OccupancyGrid) -> None:
        self._grid = msg
        h, w = int(msg.info.height), int(msg.info.width)
        if h <= 0 or w <= 0:
            return
        res = float(msg.info.resolution)
        data = np.asarray(msg.data, dtype=np.int16).reshape(h, w)
        occ = data >= int(self.get_parameter('obstacle_cell_value').value)
        key = (h, w, round(msg.info.origin.position.x, 3), round(msg.info.origin.position.y, 3))

        # Vật cản động = ô vừa chuyển từ trống (0..49) sang bị chiếm giữa 2 lần cập nhật map.
        # Nếu kích thước/gốc map đổi (SLAM mở rộng map) thì không so sánh được -> coi là tĩnh.
        dyn = np.zeros_like(occ)
        if self._prev_occ is not None and key == self._prev_grid_key:
            prev_free = (self._prev_data >= 0) & (self._prev_data < 50)
            dyn = occ & prev_free
        static = occ & ~dyn

        self._static_dist = distance_transform_edt(~static) * res if static.any() else None
        self._dyn_dist = distance_transform_edt(~dyn) * res if dyn.any() else None
        self._prev_occ = occ
        self._prev_data = data
        self._prev_grid_key = key

    def _dist_at(self, field: np.ndarray | None, x: float, y: float) -> float:
        """Khoảng cách (m) từ điểm (x, y) tới vật cản gần nhất theo trường khoảng cách."""
        if field is None or self._grid is None:
            return float('inf')
        info = self._grid.info
        col = int(math.floor((x - info.origin.position.x) / info.resolution))
        row = int(math.floor((y - info.origin.position.y) / info.resolution))
        if row < 0 or col < 0 or row >= field.shape[0] or col >= field.shape[1]:
            return 0.0
        return float(field[row, col])

    def _update_fuzzy_weights(self, goal_dist: float) -> None:
        """Tính (alpha, beta, gamma) bằng Mamdani và publish lên /dwa_weights.

        data = [alpha, beta, gamma, d_goal_norm, d_obs_norm, d_goal_m, d_obs_m]
        """
        assert self._pose is not None
        x = float(self._pose.pose.pose.position.x)
        y = float(self._pose.pose.pose.position.y)
        d_obs = self._dist_at(self._static_dist, x, y)
        v_max = float(self.get_parameter('v_max').value)
        horizon = float(self.get_parameter('trajectory_horizon').value)
        d_goal_norm = min(1.0, goal_dist / float(self.get_parameter('fuzzy_goal_norm_dist').value))
        d_obs_norm = min(1.0, d_obs / max(1e-6, v_max * horizon))
        if bool(self.get_parameter('use_fuzzy_weights').value):
            self._weights = fuzzy_infer(d_goal_norm, d_obs_norm)
        msg = Float32MultiArray()
        msg.data = [float(v) for v in (*self._weights, d_goal_norm, d_obs_norm,
                                       goal_dist, min(d_obs, 99.0))]
        self._weights_pub.publish(msg)

    def control_loop(self) -> None:
        cmd = Twist()

        if self._path is None:
            self.get_logger().info('No path received', throttle_duration_sec=2.0)
            self._publish_cmd(cmd)
            return
        if self._pose is None:
            self.get_logger().info('No pose received', throttle_duration_sec=2.0)
            self._publish_cmd(cmd)
            return

        # Goal reached check
        if self._path.poses:
            goal = self._path.poses[-1]
            dx = float(goal.pose.position.x) - float(self._pose.pose.pose.position.x)
            dy = float(goal.pose.position.y) - float(self._pose.pose.pose.position.y)
            goal_dist = math.hypot(dx, dy)
            self._update_fuzzy_weights(goal_dist)
            if goal_dist < float(self.get_parameter('goal_tolerance').value):
                self.get_logger().info('Goal reached, stopping.')
                self._path = None
                self._publish_cmd(cmd)
                return

            # Final approach: P-controller thay cho DWA khi đã gần đích
            if goal_dist < float(self.get_parameter('final_approach_radius').value):
                w_max = float(self.get_parameter('w_max').value)
                tol = float(self.get_parameter('goal_tolerance').value)
                v_lo = float(self.get_parameter('final_approach_v_min').value)
                v_hi = float(self.get_parameter('final_approach_v_max').value)
                heading_err = self._wrap_angle(
                    math.atan2(dy, dx) - self._yaw_from_pose(self._pose))
                # Khoảng cách tới đích chiếu lên hướng robot (âm = đích ở phía sau)
                along = goal_dist * math.cos(heading_err)

                if goal_dist > float(self.get_parameter('final_approach_close_radius').value):
                    # Còn xa: xoay cho thẳng hướng rồi tiến
                    cmd.angular.z = max(-w_max * 0.5, min(w_max * 0.5, 1.5 * heading_err))
                    if abs(heading_err) > math.radians(
                            float(self.get_parameter('final_approach_heading_deg').value)):
                        cmd.linear.x = 0.0
                    else:
                        cmd.linear.x = max(v_lo, min(v_hi, 0.5 * goal_dist))
                else:
                    # Sát đích: KHÔNG xoay tại chỗ (hướng tới đích rất nhiễu khi chỉ còn vài cm).
                    # Tiến/lùi theo 'along', lái nhẹ để khử lệch ngang.
                    if abs(along) < 0.01 and goal_dist < 1.6 * tol:
                        # Đã tới điểm gần nhất có thể theo hướng hiện tại -> chấp nhận
                        self.get_logger().info(
                            f'Goal reached (closest approach, dist={goal_dist:.3f}), stopping.')
                        self._path = None
                        self._publish_cmd(Twist())
                        return
                    speed = max(v_lo, min(v_hi, 0.5 * abs(along)))
                    cmd.linear.x = math.copysign(speed, along)
                    steer = math.sin(heading_err) if along >= 0.0 else -math.sin(heading_err)
                    cmd.angular.z = max(-w_max * 0.15, min(w_max * 0.15, 1.0 * steer))
                self.get_logger().info(
                    f'final approach: dist={goal_dist:.3f} v={cmd.linear.x:.2f} w={cmd.angular.z:.2f}',
                    throttle_duration_sec=0.5,
                )
                self._publish_cmd(cmd)
                return

        target = self._select_target_point()
        if target is None:
            self.get_logger().info('No target point selected', throttle_duration_sec=2.0)
            self._publish_cmd(cmd)
            return

        v_max = float(self.get_parameter('v_max').value)
        w_max = float(self.get_parameter('w_max').value)

        # Gate forward velocity when heading error is too large — rotate first, then move
        align_threshold = math.radians(float(self.get_parameter('align_heading_threshold_deg').value))
        tx, ty = target
        pose_x = float(self._pose.pose.pose.position.x)
        pose_y = float(self._pose.pose.pose.position.y)
        target_angle = math.atan2(ty - pose_y, tx - pose_x)
        heading_diff = abs(self._wrap_angle(target_angle - self._yaw_from_pose(self._pose)))

        # Cache scoring params once — avoid repeated get_parameter inside inner loop
        self._traj_dt = float(self.get_parameter('trajectory_dt').value)
        self._traj_horizon = float(self.get_parameter('trajectory_horizon').value)
        self._col_horizon = float(self.get_parameter('collision_horizon').value)
        self._col_threshold = int(self.get_parameter('collision_cost_threshold').value)
        self._unknown_free = bool(self.get_parameter('treat_unknown_as_free').value)
        self._v_max = v_max
        self._lambda = float(self.get_parameter('dwa_lambda').value)
        self._clear_ref = float(self.get_parameter('clearance_ref').value)
        self._target_dist0 = max(0.1, math.hypot(tx - pose_x, ty - pose_y))

        if heading_diff > align_threshold:
            # Rotate-only: skip forward samples entirely
            v_samples = np.array([0.0])
        else:
            v_samples = np.linspace(0.0, v_max, 6)
        w_samples = np.linspace(-w_max, w_max, 21)

        best_score = float('inf')
        best_v = 0.0
        best_w = 0.0
        all_collide = True

        for v in v_samples:
            for w in w_samples:
                score = self._score_trajectory(float(v), float(w), target)
                if score < float('inf'):
                    all_collide = False
                if score < best_score:
                    best_score = score
                    best_v = float(v)
                    best_w = float(w)

        # Recovery: if every trajectory collides, rotate toward target
        if all_collide:
            self.get_logger().warn('All trajectories blocked — rotating for recovery.', throttle_duration_sec=1.0)
            tx, ty = target
            dx = tx - float(self._pose.pose.pose.position.x)
            dy = ty - float(self._pose.pose.pose.position.y)
            angle_to_target = math.atan2(dy, dx)
            angle_diff = self._wrap_angle(angle_to_target - self._yaw_from_pose(self._pose))
            cmd.linear.x = 0.0
            cmd.angular.z = math.copysign(w_max * 0.5, angle_diff)
            self._publish_cmd(cmd)
            return

        cmd.linear.x = best_v
        cmd.angular.z = best_w
        self.get_logger().info(
            f'cmd_vel: v={best_v:.2f} w={best_w:.2f}  target=({target[0]:.2f},{target[1]:.2f})  '
            f'fuzzy a={self._weights[0]:.2f} b={self._weights[1]:.2f} g={self._weights[2]:.2f}',
            throttle_duration_sec=0.5,
        )
        self._publish_cmd(cmd)

    def _publish_cmd(self, twist: Twist) -> None:
        if self._use_stamped:
            stamped = TwistStamped()
            stamped.header.stamp = self.get_clock().now().to_msg()
            stamped.header.frame_id = 'base_link'
            stamped.twist = twist
            self._cmd_publisher.publish(stamped)
        else:
            self._cmd_publisher.publish(twist)

    def _select_target_point(self) -> tuple[float, float] | None:
        """Pure-pursuit lookahead: intersect a circle of radius lookahead with path segments.
        This guarantees the target always lies exactly on the path arc, so curved
        paths are tracked smoothly instead of cut as straight lines."""
        assert self._path is not None and self._pose is not None
        rx = float(self._pose.pose.pose.position.x)
        ry = float(self._pose.pose.pose.position.y)
        lookahead = float(self.get_parameter('lookahead_distance').value)

        poses = self._path.poses
        if not poses:
            return None

        # Find the closest waypoint index so we only search forward on the path
        closest_idx = 0
        min_d = float('inf')
        for i, p in enumerate(poses):
            d = math.hypot(float(p.pose.position.x) - rx, float(p.pose.position.y) - ry)
            if d < min_d:
                min_d = d
                closest_idx = i

        # Walk path segments from closest waypoint; find the farthest intersection
        # of each segment with the lookahead circle — pure-pursuit carrot point.
        target: tuple[float, float] | None = None
        for i in range(closest_idx, len(poses) - 1):
            ax = float(poses[i].pose.position.x)
            ay = float(poses[i].pose.position.y)
            bx = float(poses[i + 1].pose.position.x)
            by = float(poses[i + 1].pose.position.y)

            dx, dy = bx - ax, by - ay
            fx, fy = ax - rx, ay - ry
            a = dx * dx + dy * dy
            if a < 1e-10:
                continue
            b = 2.0 * (fx * dx + fy * dy)
            c = fx * fx + fy * fy - lookahead * lookahead
            disc = b * b - 4.0 * a * c
            if disc < 0.0:
                continue

            sqrt_disc = math.sqrt(disc)
            # t2 is the farther intersection along the segment direction
            t = (-b + sqrt_disc) / (2.0 * a)
            if 0.0 <= t <= 1.0:
                target = (ax + t * dx, ay + t * dy)
                # keep searching: a later segment may push the carrot further ahead
            # LƯU Ý: bản cũ có nhánh fallback kẹp t về [0,1] -> khi phần path còn lại
            # ngắn hơn lookahead thì t bị kẹp về 0 => target = điểm đầu path = chính
            # vị trí robot => DWA chọn v=0,w=0 và robot đứng im cách đích ~0.4 m.

        if target is not None:
            return target

        last = poses[-1]
        lx, ly = float(last.pose.position.x), float(last.pose.position.y)
        # Phần path còn lại nằm gọn trong vòng lookahead -> đi thẳng tới đích
        if math.hypot(lx - rx, ly - ry) <= lookahead:
            return lx, ly
        # Robot lệch xa khỏi path (vòng lookahead không cắt path) -> quay về waypoint kế tiếp
        nxt = poses[min(closest_idx + 1, len(poses) - 1)]
        return float(nxt.pose.position.x), float(nxt.pose.position.y)

    def _score_trajectory(self, v: float, w: float, target: tuple[float, float]) -> float:
        """Score a (v, w) trajectory. Lower is better. Returns inf if collision."""
        assert self._pose is not None
        x = float(self._pose.pose.pose.position.x)
        y = float(self._pose.pose.pose.position.y)
        yaw = self._yaw_from_pose(self._pose)
        steps = max(1, int(self._traj_horizon / self._traj_dt))
        collision_steps = max(1, int(self._col_horizon / self._traj_dt))

        clear_sta = float('inf')
        clear_dyn = float('inf')
        for i in range(steps):
            x += v * math.cos(yaw) * self._traj_dt
            y += v * math.sin(yaw) * self._traj_dt
            yaw = self._wrap_angle(yaw + w * self._traj_dt)
            if i < collision_steps and self._grid is not None and self._is_occupied(self._grid, x, y):
                return float('inf')
            if i % 2 == 0 or i == steps - 1:
                clear_sta = min(clear_sta, self._dist_at(self._static_dist, x, y))
                clear_dyn = min(clear_dyn, self._dist_at(self._dyn_dist, x, y))

        final_dist = math.hypot(target[0] - x, target[1] - y)
        target_heading = math.atan2(target[1] - y, target[0] - x)
        heading_error = abs(self._wrap_angle(target_heading - yaw))

        # Các thành phần chi phí, đều chuẩn hoá về ~[0, 1] (nhỏ hơn = tốt hơn):
        #   head      : tiến về sub-goal + căn hướng tới sub-goal
        #   dist_sta  : gần vật cản tĩnh
        #   vel       : chạy chậm
        #   dist_dyna : gần vật cản động
        head = 0.5 * min(final_dist / self._target_dist0, 2.0) + 0.5 * heading_error / math.pi
        dist_sta = 1.0 - min(clear_sta, self._clear_ref) / self._clear_ref
        dist_dyna = 1.0 - min(clear_dyn, self._clear_ref) / self._clear_ref
        vel = 1.0 - v / self._v_max if self._v_max > 0.0 else 0.0
        alpha, beta, gamma = self._weights
        return alpha * head + beta * dist_sta + gamma * vel + self._lambda * dist_dyna

    def _is_occupied(self, grid: OccupancyGrid, x: float, y: float) -> bool:
        origin = grid.info.origin.position
        resolution = float(grid.info.resolution)
        if resolution <= 0.0:
            return True
        col = int(math.floor((x - origin.x) / resolution))
        row = int(math.floor((y - origin.y) / resolution))
        if row < 0 or col < 0 or row >= grid.info.height or col >= grid.info.width:
            return True
        value = int(grid.data[row * grid.info.width + col])
        if value < 0:
            return not self._unknown_free
        return value >= self._col_threshold

    def _yaw_from_pose(self, msg: PoseWithCovarianceStamped) -> float:
        q = msg.pose.pose.orientation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        return math.atan2(siny_cosp, cosy_cosp)

    @staticmethod
    def _wrap_angle(angle: float) -> float:
        return math.atan2(math.sin(angle), math.cos(angle))


def main(args=None) -> None:
    rclpy.init(args=args)
    node = DWAPlannerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
