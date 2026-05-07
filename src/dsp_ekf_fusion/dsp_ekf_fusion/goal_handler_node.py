#!/usr/bin/env python3

import rclpy
from rclpy.action import ActionServer
from rclpy.node import Node
from nav2_msgs.action import NavigateToPose
from geometry_msgs.msg import PoseStamped


class GoalHandlerNode(Node):
    def __init__(self):
        super().__init__('goal_handler_node')
        self._action_server = ActionServer(
            self,
            NavigateToPose,
            'navigate_to_pose',
            self.execute_callback
        )
        self._goal_publisher = self.create_publisher(PoseStamped, '/goal_pose', 10)
        self.get_logger().info('Goal Handler Node started')

    def execute_callback(self, goal_handle):
        self.get_logger().info('Received navigation goal')
        goal_pose = PoseStamped()
        goal_pose.header = goal_handle.request.pose.header
        goal_pose.pose = goal_handle.request.pose.pose
        self._goal_publisher.publish(goal_pose)
        self.get_logger().info('Published goal pose to /goal_pose')

        # Assume success immediately
        goal_handle.succeed()
        result = NavigateToPose.Result()
        return result


def main(args=None):
    rclpy.init(args=args)
    node = GoalHandlerNode()
    rclpy.spin(node)
    rclpy.shutdown()


if __name__ == '__main__':
    main()