#!/usr/bin/env python3
"""Cầu nối action NavigateToPose (nút "Nav2 Goal" trong RViz) -> /goal_pose.

Action chỉ báo SUCCEEDED khi robot (theo /ekf_pose) thực sự vào trong
goal_tolerance quanh đích; trong lúc đi gửi feedback distance_remaining.
Hủy goal trong RViz -> gửi lệnh dừng lên /cmd_vel.
"""

import math
import time

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from nav2_msgs.action import NavigateToPose
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, TwistStamped


class GoalHandlerNode(Node):
    def __init__(self):
        super().__init__('goal_handler_node')
        self.declare_parameter('pose_topic', '/ekf_pose')
        # Nên bằng goal_tolerance của dwa_planner_node (0.05) + sai số làm tròn ô lưới của A* (~3.5 cm)
        self.declare_parameter('goal_tolerance', 0.09)
        self.declare_parameter('timeout_sec', 300.0)

        cb_group = ReentrantCallbackGroup()
        self._pose = None
        self._active_goal_id = None

        self._goal_publisher = self.create_publisher(PoseStamped, '/goal_pose', 10)
        self._cmd_publisher = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.create_subscription(
            PoseWithCovarianceStamped,
            self.get_parameter('pose_topic').value,
            self._pose_callback, 10, callback_group=cb_group)

        self._action_server = ActionServer(
            self,
            NavigateToPose,
            'navigate_to_pose',
            execute_callback=self.execute_callback,
            goal_callback=lambda _req: GoalResponse.ACCEPT,
            cancel_callback=lambda _gh: CancelResponse.ACCEPT,
            callback_group=cb_group,
        )
        self.get_logger().info('Goal Handler Node started')

    def _pose_callback(self, msg: PoseWithCovarianceStamped) -> None:
        self._pose = msg

    def _distance_to(self, goal: PoseStamped) -> float:
        if self._pose is None:
            return float('inf')
        p = self._pose.pose.pose.position
        g = goal.pose.position
        return math.hypot(g.x - p.x, g.y - p.y)

    def _stop_robot(self) -> None:
        stop = TwistStamped()
        stop.header.stamp = self.get_clock().now().to_msg()
        stop.header.frame_id = 'base_link'
        self._cmd_publisher.publish(stop)

    def execute_callback(self, goal_handle):
        goal_id = bytes(goal_handle.goal_id.uuid)
        self._active_goal_id = goal_id

        goal_pose = PoseStamped()
        goal_pose.header = goal_handle.request.pose.header
        goal_pose.pose = goal_handle.request.pose.pose
        self._goal_publisher.publish(goal_pose)
        self.get_logger().info(
            f'Received navigation goal ({goal_pose.pose.position.x:.2f}, '
            f'{goal_pose.pose.position.y:.2f}) -> published to /goal_pose')

        tolerance = float(self.get_parameter('goal_tolerance').value)
        timeout = float(self.get_parameter('timeout_sec').value)
        start_wall = time.monotonic()
        feedback = NavigateToPose.Feedback()
        result = NavigateToPose.Result()

        while rclpy.ok():
            # Goal mới đè lên goal cũ
            if self._active_goal_id != goal_id:
                self.get_logger().info('Goal preempted by a newer goal.')
                goal_handle.abort()
                return result

            if goal_handle.is_cancel_requested:
                self._stop_robot()
                goal_handle.canceled()
                self.get_logger().info('Goal canceled.')
                return result

            dist = self._distance_to(goal_pose)
            if dist < tolerance:
                goal_handle.succeed()
                self.get_logger().info(f'Goal reached (dist={dist:.2f} m).')
                return result

            elapsed = time.monotonic() - start_wall
            if elapsed > timeout:
                self._stop_robot()
                goal_handle.abort()
                self.get_logger().warn(f'Goal timed out after {timeout:.0f} s (dist={dist:.2f} m).')
                return result

            if self._pose is not None:
                feedback.current_pose.header = self._pose.header
                feedback.current_pose.pose = self._pose.pose.pose
            feedback.distance_remaining = float(dist) if math.isfinite(dist) else 0.0
            feedback.navigation_time.sec = int(elapsed)
            goal_handle.publish_feedback(feedback)
            time.sleep(0.2)

        return result


def main(args=None):
    rclpy.init(args=args)
    node = GoalHandlerNode()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
