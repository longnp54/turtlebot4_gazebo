#!/usr/bin/env python3

from __future__ import annotations

import math
from collections import deque
from typing import Optional

import numpy as np

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import Imu, LaserScan


def _yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


# Hằng số dùng chung, tạo một lần duy nhất
_H_IMU   = np.array([[0.0, 0.0, 1.0]], dtype=float)   # (1,3)
_H_LIDAR = np.array([[1.0, 0.0, 0.0],
                     [0.0, 1.0, 0.0]], dtype=float)    # (2,3)
_I3 = np.eye(3, dtype=float)


class MultiSensorEKF(Node):
    def __init__(self) -> None:
        super().__init__('dsp_ekf_fusion_node')

        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('imu_topic', '/imu')
        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('frame_id', 'map')
        self.declare_parameter('child_frame_id', 'base_link')
        self.declare_parameter('publish_path', True)
        self.declare_parameter('max_path_length', 300)
        self.declare_parameter('initial_x', 0.0)
        self.declare_parameter('initial_y', 0.0)
        self.declare_parameter('initial_theta', 0.0)
        self.declare_parameter('process_noise_xy', 1e-3)
        self.declare_parameter('process_noise_theta', 5e-3)
        self.declare_parameter('imu_heading_noise', 1e-2)
        self.declare_parameter('imu_integration_rate_hz', 200.0)
        self.declare_parameter('imu_window_size', 30)
        self.declare_parameter('imu_r_min', 1e-6)
        self.declare_parameter('odom_window_size', 30)
        self.declare_parameter('q_theta_min', 1e-6)
        self.declare_parameter('adaptive_blend_alpha', 0.15)
        self.declare_parameter('confidence_ema_alpha', 0.35)
        self.declare_parameter('lidar_confidence_cap', 1.0)
        # Nguồn vị trí tuyệt đối (map frame) để sửa drift của odom:
        #   - chế độ SLAM: slam_toolbox publish '/pose'
        #   - chế độ localization (AMCL): đổi thành '/amcl_pose'
        self.declare_parameter('amcl_topic', '/pose')
        self.declare_parameter('lidar_base_noise', 0.10)
        self.declare_parameter('lidar_conf_threshold', 0.3)

        self.state = np.array([
            float(self.get_parameter('initial_x').value),
            float(self.get_parameter('initial_y').value),
            float(self.get_parameter('initial_theta').value),
        ], dtype=float)
        self.covariance = np.diag([0.5, 0.5, 0.2]).astype(float)
        self.process_noise = np.diag([
            float(self.get_parameter('process_noise_xy').value) ** 2,
            float(self.get_parameter('process_noise_xy').value) ** 2,
            float(self.get_parameter('process_noise_theta').value) ** 2,
        ]).astype(float)
        self.imu_heading_noise = float(self.get_parameter('imu_heading_noise').value) ** 2
        self.imu_dt = 1.0 / float(self.get_parameter('imu_integration_rate_hz').value)

        self.last_odom_stamp: Optional[rclpy.time.Time] = None
        self.last_imu_stamp: Optional[rclpy.time.Time] = None
        self.imu_heading_estimate = self.state[2]
        self.last_imu_omega: float = 0.0
        self.scan_valid_ratio = 0.0
        self.scan_valid_ratio_ema = 0.0

        imu_window = int(self.get_parameter('imu_window_size').value)
        self.imu_r_min = float(self.get_parameter('imu_r_min').value)
        self.imu_innovation_buffer: deque[float] = deque(maxlen=imu_window)

        odom_window = int(self.get_parameter('odom_window_size').value)
        self._q_theta_nominal = float(self.get_parameter('process_noise_theta').value) ** 2
        self._q_theta_min = float(self.get_parameter('q_theta_min').value)
        self._adaptive_blend_alpha = float(self.get_parameter('adaptive_blend_alpha').value)
        self._confidence_ema_alpha = float(self.get_parameter('confidence_ema_alpha').value)
        self._lidar_confidence_cap = float(self.get_parameter('lidar_confidence_cap').value)
        self.odom_discrepancy_buffer: deque[float] = deque(maxlen=odom_window)

        # Path giới hạn số điểm để tránh tăng RAM vô hạn
        max_path = int(self.get_parameter('max_path_length').value)
        self._path_poses: deque[PoseStamped] = deque(maxlen=max_path)
        self._publish_path = bool(self.get_parameter('publish_path').value)

        self.pose_pub = self.create_publisher(PoseWithCovarianceStamped, '/ekf_pose', 10)
        self.path_pub = self.create_publisher(Path, '/ekf_path', 10)
        self.debug_pub = self.create_publisher(PoseStamped, '/ekf_debug_pose', 10)

        self._frame_id: str = self.get_parameter('frame_id').value

        sensor_qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
        )

        self._lidar_base_noise = float(self.get_parameter('lidar_base_noise').value) ** 2
        self._lidar_conf_threshold = float(self.get_parameter('lidar_conf_threshold').value)

        # RELIABLE + VOLATILE: tương thích cả với slam_toolbox (/pose, volatile)
        # lẫn AMCL (/amcl_pose, transient_local).
        amcl_qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
        )

        self.create_subscription(Odometry, self.get_parameter('odom_topic').value,
                                 self.odom_callback, sensor_qos)
        self.create_subscription(Imu, self.get_parameter('imu_topic').value,
                                 self.imu_callback, sensor_qos)
        self.create_subscription(LaserScan, self.get_parameter('scan_topic').value,
                                 self.scan_callback, sensor_qos)
        self.create_subscription(PoseWithCovarianceStamped,
                                 self.get_parameter('amcl_topic').value,
                                 self.amcl_callback, amcl_qos)

        self.timer = self.create_timer(0.1, self.publish_state)
        self.get_logger().info('dsp_ekf_fusion node started.')

    # ------------------------------------------------------------------
    def odom_callback(self, msg: Odometry) -> None:
        current_time = rclpy.time.Time.from_msg(msg.header.stamp)
        if self.last_odom_stamp is None:
            self.last_odom_stamp = current_time
            return
        dt = (current_time - self.last_odom_stamp).nanoseconds * 1e-9
        self.last_odom_stamp = current_time
        if dt <= 0.0 or dt > 1.0:
            return
        omega_enc = float(msg.twist.twist.angular.z)

        # Discrepancy ω_enc vs ω_imu → phát hiện wheel slip
        discrepancy = omega_enc - self.last_imu_omega
        self.odom_discrepancy_buffer.append(discrepancy)

        # Khi buffer đầy → adaptive Q_theta = mean(discrepancy²)
        if len(self.odom_discrepancy_buffer) == self.odom_discrepancy_buffer.maxlen:
            q_adaptive = float(np.mean(
                np.fromiter(self.odom_discrepancy_buffer, dtype=float,
                            count=self.odom_discrepancy_buffer.maxlen) ** 2
            ))
            q_target = max(max(q_adaptive, self._q_theta_nominal), self._q_theta_min)
            self.process_noise[2, 2] = (
                (1.0 - self._adaptive_blend_alpha) * float(self.process_noise[2, 2])
                + self._adaptive_blend_alpha * q_target
            )

        self.predict(float(msg.twist.twist.linear.x), omega_enc, dt)

    def imu_callback(self, msg: Imu) -> None:
        current_time = rclpy.time.Time.from_msg(msg.header.stamp)
        if self.last_imu_stamp is None:
            self.last_imu_stamp = current_time
            return
        dt = (current_time - self.last_imu_stamp).nanoseconds * 1e-9
        self.last_imu_stamp = current_time
        if dt <= 0.0 or dt > 1.0:
            dt = self.imu_dt
        omega_imu = float(msg.angular_velocity.z)
        self.last_imu_omega = omega_imu
        self.imu_heading_estimate = self._wrap_angle(
            self.imu_heading_estimate + omega_imu * dt)
        self.update_heading(self.imu_heading_estimate)

    def scan_callback(self, msg: LaserScan) -> None:
        total = len(msg.ranges)
        if total == 0:
            return
        valid_ranges = [v for v in msg.ranges if math.isfinite(v) and msg.range_min <= v <= msg.range_max]
        valid = len(valid_ranges)
        self.scan_valid_ratio = valid / total

        if valid > 0 and msg.range_max > msg.range_min:
            mean_range_score = float(np.mean(valid_ranges) / msg.range_max)
        else:
            mean_range_score = 0.0

        # Confidence is driven by both measurement density and how much free space the scan sees.
        # This keeps the filter responsive in open space while still softening wall-adjacent noise.
        scan_confidence = 0.65 * self.scan_valid_ratio + 0.35 * mean_range_score

        if self.scan_valid_ratio_ema == 0.0:
            self.scan_valid_ratio_ema = scan_confidence
        else:
            self.scan_valid_ratio_ema = (
                (1.0 - self._confidence_ema_alpha) * self.scan_valid_ratio_ema
                + self._confidence_ema_alpha * scan_confidence
            )

    def amcl_callback(self, msg: PoseWithCovarianceStamped) -> None:
        # Ch.VI Fallback Logic: confidence-based LiDAR update
        c = min(self.scan_valid_ratio_ema, self._lidar_confidence_cap)
        
        # c_k < 0.3 → ignore LiDAR (predict-only mode)
        if c < self._lidar_conf_threshold:
            self.get_logger().warn(f'LiDAR confidence {c:.2f} < threshold {self._lidar_conf_threshold} → skip update')
            return
        
        x_meas = float(msg.pose.pose.position.x)
        y_meas = float(msg.pose.pose.position.y)
        self.update_position(x_meas, y_meas, c)

    # ------------------------------------------------------------------
    def predict(self, v: float, w: float, dt: float) -> None:
        theta = float(self.state[2])
        self.state[0] += v * math.cos(theta) * dt
        self.state[1] += v * math.sin(theta) * dt
        self.state[2] = self._wrap_angle(self.state[2] + w * dt)

        F = np.array([
            [1.0, 0.0, -v * math.sin(theta) * dt],
            [0.0, 1.0,  v * math.cos(theta) * dt],
            [0.0, 0.0,  1.0],
        ], dtype=float)
        self.covariance = F @ self.covariance @ F.T + self.process_noise

    def update_heading(self, z_theta: float) -> None:
        # innovation (scalar)
        innov = self._wrap_angle(z_theta - float(self.state[2]))
        self.imu_innovation_buffer.append(innov)

        # Adaptive R: cập nhật mỗi khi buffer đầy
        if len(self.imu_innovation_buffer) == self.imu_innovation_buffer.maxlen:
            hph = float((_H_IMU @ self.covariance @ _H_IMU.T)[0, 0])
            r_mle = float(np.mean(np.fromiter(
                self.imu_innovation_buffer, dtype=float, count=self.imu_innovation_buffer.maxlen
            ) ** 2)) - hph
            r_target = max(r_mle, self.imu_r_min)
            self.imu_heading_noise = (
                (1.0 - self._adaptive_blend_alpha) * float(self.imu_heading_noise)
                + self._adaptive_blend_alpha * r_target
            )

        s = float((_H_IMU @ self.covariance @ _H_IMU.T)[0, 0]) + self.imu_heading_noise
        k = (self.covariance @ _H_IMU.T) / s          # (3,1)
        self.state = self.state + (k[:, 0] * innov)
        self.state[2] = self._wrap_angle(float(self.state[2]))
        self.covariance = (_I3 - k @ _H_IMU) @ self.covariance

    def update_position(self, x_meas: float, y_meas: float, confidence: float) -> None:
        # Ch.VI Map-Matching Confidence: R_lidar = σ²_base / c²
        # High confidence (c > 0.7) → small R (trust LiDAR)
        # Low confidence (c < 0.3) → large R (filtered by amcl_callback)
        r = self._lidar_base_noise / (confidence ** 2)
        R = np.diag([r, r])

        z = np.array([x_meas, y_meas], dtype=float)
        innov = z - (_H_LIDAR @ self.state)

        S = _H_LIDAR @ self.covariance @ _H_LIDAR.T + R      # (2,2)
        K = self.covariance @ _H_LIDAR.T @ np.linalg.inv(S)  # (3,2)

        self.state = self.state + K @ innov
        self.state[2] = self._wrap_angle(float(self.state[2]))
        self.covariance = (_I3 - K @ _H_LIDAR) @ self.covariance

    # ------------------------------------------------------------------
    def publish_state(self) -> None:
        now = self.get_clock().now().to_msg()

        pose_msg = PoseWithCovarianceStamped()
        pose_msg.header.stamp = now
        pose_msg.header.frame_id = self._frame_id
        pose_msg.pose.pose.position.x = float(self.state[0])
        pose_msg.pose.pose.position.y = float(self.state[1])
        pose_msg.pose.pose.position.z = 0.0
        half_yaw = float(self.state[2]) / 2.0
        pose_msg.pose.pose.orientation.z = math.sin(half_yaw)
        pose_msg.pose.pose.orientation.w = math.cos(half_yaw)

        cov = np.zeros(36, dtype=float)
        cov[0]  = float(self.covariance[0, 0])
        cov[1]  = float(self.covariance[0, 1])
        cov[6]  = float(self.covariance[1, 0])
        cov[7]  = float(self.covariance[1, 1])
        cov[35] = float(self.covariance[2, 2])
        pose_msg.pose.covariance = cov.tolist()
        self.pose_pub.publish(pose_msg)

        debug_msg = PoseStamped()
        debug_msg.header = pose_msg.header
        debug_msg.pose = pose_msg.pose.pose
        self.debug_pub.publish(debug_msg)

        if self._publish_path:
            self._path_poses.append(debug_msg)
            path_msg = Path()
            path_msg.header.stamp = now
            path_msg.header.frame_id = self._frame_id
            path_msg.poses = list(self._path_poses)
            self.path_pub.publish(path_msg)

    @staticmethod
    def _wrap_angle(angle: float) -> float:
        return math.atan2(math.sin(angle), math.cos(angle))


def main(args=None) -> None:
    rclpy.init(args=args)
    node = MultiSensorEKF()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
