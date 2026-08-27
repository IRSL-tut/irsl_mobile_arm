#!/usr/bin/env python3

import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_msgs.srv import ComputePathToPose
from nav_msgs.msg import Path
from rclpy.node import Node

class MakePlanSampleNode(Node):
    def __init__(self):
        super().__init__('make_plan_sample')
        self.publisher = self.create_publisher(Path, 'make_plan_path', 10)
        self.make_plan_client = self.create_client(ComputePathToPose, 'compute_path_to_pose')

    def make_plan(self):
        if not self.make_plan_client.wait_for_service(timeout_sec=10.0):
            self.get_logger().error('compute_path_to_pose service is unavailable.')
            return False

        timestamp = self.get_clock().now().to_msg()
        start = PoseStamped()
        start.header.stamp = timestamp
        start.header.frame_id = 'map'
        start.pose.position.x = 1.8
        start.pose.position.y = 2.0
        start.pose.orientation.w = 1.0

        goal = PoseStamped()
        goal.header.stamp = timestamp
        goal.header.frame_id = 'map'
        goal.pose.position.x = 1.8
        goal.pose.position.y = -2.0
        goal.pose.orientation.w = 1.0

        request = ComputePathToPose.Request()
        request.start = start
        request.goal = goal
        request.use_start = True
        future = self.make_plan_client.call_async(request)
        rclpy.spin_until_future_complete(self, future)

        if future.result() is None:
            self.get_logger().error(f'Path planning failed: {future.exception()}')
            return False

        path = future.result().path
        path.header.stamp = self.get_clock().now().to_msg()
        self.publisher.publish(path)
        self.get_logger().info('Path planning succeeded.')
        return True

if __name__ == '__main__':
    rclpy.init()
    node = MakePlanSampleNode()
    try:
        node.make_plan()
    finally:
        node.destroy_node()
        rclpy.shutdown()