#!/usr/bin/env python3
"""Ghi dữ liệu một lần chạy để vẽ hình cho báo cáo.

Chạy ở terminal 2 TRONG LÚC mô phỏng đang chạy (./run_sim.sh), rồi đặt goal
trong RViz. Khi robot tới đích, nhấn Ctrl+C -> lưu file runs/run_<thời gian>.npz

    python3 tools/record_run.py

Ghi lại:
  /map                     bản đồ SLAM (bản mới nhất)
  /planned_path            mọi path A* (kèm thời điểm)
  /ekf_pose                ước lượng TS-AKF
  /sim_ground_truth_pose   vị trí thật từ Gazebo (ground truth độc lập)
  /pose                    pose của slam_toolbox (để so sánh thêm)
  /cmd_vel                 lệnh vận tốc DWA
  /dwa_weights             Float32MultiArray [alpha, beta, gamma, d_goal_norm, d_obs_norm, ...]
"""

import math
import os
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from geometry_msgs.msg import PoseWithCovarianceStamped, TwistStamped
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from std_msgs.msg import Float32MultiArray


def _yaw(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def _t(stamp) -> float:
    return stamp.sec + stamp.nanosec * 1e-9


class RunRecorder(Node):
    def __init__(self) -> None:
        super().__init__(
            'run_recorder',
            parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, True)])
        self.map_msg = None
        self.ekf, self.gt, self.slam, self.cmd, self.weights = [], [], [], [], []
        self.paths = []          # (path_id, t, x, y)
        self._path_id = 0

        map_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, '/map', self._on_map, map_qos)
        self.create_subscription(Path, '/planned_path', self._on_path, 10)
        self.create_subscription(PoseWithCovarianceStamped, '/ekf_pose', self._on_ekf, 50)
        self.create_subscription(Odometry, '/sim_ground_truth_pose', self._on_gt, qos_profile_sensor_data)
        self.create_subscription(PoseWithCovarianceStamped, '/pose', self._on_slam, 10)
        self.create_subscription(TwistStamped, '/cmd_vel', self._on_cmd, 50)
        self.create_subscription(Float32MultiArray, '/dwa_weights', self._on_weights, 50)
        self.create_timer(5.0, self._status)
        self.get_logger().info('Đang ghi... đặt goal trong RViz, nhấn Ctrl+C khi xong.')

    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_map(self, m: OccupancyGrid) -> None:
        self.map_msg = m

    def _on_path(self, m: Path) -> None:
        t = self._now()
        for p in m.poses:
            self.paths.append((self._path_id, t, p.pose.position.x, p.pose.position.y))
        self._path_id += 1

    def _on_ekf(self, m: PoseWithCovarianceStamped) -> None:
        p = m.pose.pose
        self.ekf.append((_t(m.header.stamp), p.position.x, p.position.y, _yaw(p.orientation)))

    def _on_gt(self, m: Odometry) -> None:
        p = m.pose.pose
        self.gt.append((_t(m.header.stamp), p.position.x, p.position.y, _yaw(p.orientation)))

    def _on_slam(self, m: PoseWithCovarianceStamped) -> None:
        p = m.pose.pose
        self.slam.append((_t(m.header.stamp), p.position.x, p.position.y, _yaw(p.orientation)))

    def _on_cmd(self, m: TwistStamped) -> None:
        self.cmd.append((self._now(), m.twist.linear.x, m.twist.angular.z))

    def _on_weights(self, m: Float32MultiArray) -> None:
        # [alpha, beta, gamma, d_goal_norm, d_obs_norm, d_goal_m, d_obs_m]
        if len(m.data) >= 3:
            vals = list(m.data[:7]) + [float('nan')] * (7 - min(7, len(m.data)))
            self.weights.append((self._now(), *vals))

    def _status(self) -> None:
        self.get_logger().info(
            f'map={"OK" if self.map_msg else "chưa có"} ekf={len(self.ekf)} gt={len(self.gt)} '
            f'slam={len(self.slam)} paths={self._path_id} cmd={len(self.cmd)} weights={len(self.weights)}')

    def save(self, out_dir: str) -> str:
        os.makedirs(out_dir, exist_ok=True)
        fn = os.path.join(out_dir, time.strftime('run_%Y%m%d_%H%M%S.npz'))
        data = {
            'ekf': np.array(self.ekf, dtype=float).reshape(-1, 4),
            'gt': np.array(self.gt, dtype=float).reshape(-1, 4),
            'slam': np.array(self.slam, dtype=float).reshape(-1, 4),
            'cmd': np.array(self.cmd, dtype=float).reshape(-1, 3),
            'weights': np.array(self.weights, dtype=float).reshape(-1, 8),
            'paths': np.array(self.paths, dtype=float).reshape(-1, 4),
        }
        if self.map_msg is not None:
            info = self.map_msg.info
            data['map'] = np.array(self.map_msg.data, dtype=np.int8).reshape(info.height, info.width)
            data['map_info'] = np.array([info.resolution, info.origin.position.x, info.origin.position.y])
        np.savez_compressed(fn, **data)
        return fn


def main() -> None:
    rclpy.init()
    node = RunRecorder()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    out_dir = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'runs')
    fn = node.save(os.path.normpath(out_dir))
    print(f'\nĐã lưu: {fn}')
    print(f'Vẽ hình: python3 tools/make_figures.py {fn}')
    node.destroy_node()
    if rclpy.ok():
        rclpy.shutdown()


if __name__ == '__main__':
    main()
