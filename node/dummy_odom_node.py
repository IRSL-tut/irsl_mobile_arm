#!/usr/bin/env python3

import math
import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from tf2_ros import TransformBroadcaster

class DummyOdometryPublisher(Node):
    def __init__(self):
        super().__init__('dummy_odom_publisher')
        self.declare_parameter('child_frame', 'base_link')
        self.child_frame = self.get_parameter('child_frame').value
        self.odom_publisher = self.create_publisher(Odometry, 'odom', 10)
        self.transform_broadcaster = TransformBroadcaster(self)
        self.create_subscription(Twist, 'cmd_vel', self.twist_callback, 10)
        self.create_timer(0.04, self.publish_odometry)

        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        self.previous_velocity = Twist()
        self.previous_time = None

    def twist_callback(self, message):
        now = self.get_clock().now()
        if self.previous_time is not None:
            elapsed = (now - self.previous_time).nanoseconds / 1e9
            cosine = math.cos(self.theta)
            sine = math.sin(self.theta)
            self.x += elapsed * (
                cosine * self.previous_velocity.linear.x - sine * self.previous_velocity.linear.y
            )
            self.y += elapsed * (
                sine * self.previous_velocity.linear.x + cosine * self.previous_velocity.linear.y
            )
            self.theta += elapsed * self.previous_velocity.angular.z

        self.previous_velocity = message
        self.previous_time = now

    def publish_odometry(self):
        timestamp = self.get_clock().now().to_msg()
        half_theta = self.theta * 0.5

        odometry = Odometry()
        odometry.header.stamp = timestamp
        odometry.header.frame_id = 'odom'
        odometry.child_frame_id = self.child_frame
        odometry.pose.covariance = [0.01, 0.0, 0.0, 0.0, 0.0, 0.0,
                                     0.0, 0.01, 0.0, 0.0, 0.0, 0.0,
                                     0.0, 0.0, 10.0, 0.0, 0.0, 0.0,
                                     0.0, 0.0, 0.0, 10.0, 0.0, 0.0,
                                     0.0, 0.0, 0.0, 0.0, 10.0, 0.0,
                                     0.0, 0.0, 0.0, 0.0, 0.0, 0.1]
        odometry.pose.pose.position.x = self.x
        odometry.pose.pose.position.y = self.y
        odometry.pose.pose.orientation.z = math.sin(half_theta)
        odometry.pose.pose.orientation.w = math.cos(half_theta)
        odometry.twist.covariance = [0.004, 0.0, 0.0, 0.0, 0.0, 0.0,
                                      0.0, 0.004, 0.0, 0.0, 0.0, 0.0,
                                      0.0, 0.0, 10.0, 0.0, 0.0, 0.0,
                                      0.0, 0.0, 0.0, 10.0, 0.0, 0.0,
                                      0.0, 0.0, 0.0, 0.0, 10.0, 0.0,
                                      0.0, 0.0, 0.0, 0.0, 0.0, 0.04]
        odometry.twist.twist = self.previous_velocity
        self.odom_publisher.publish(odometry)

        transform = TransformStamped()
        transform.header.stamp = timestamp
        transform.header.frame_id = 'odom'
        transform.child_frame_id = self.child_frame
        transform.transform.translation.x = self.x
        transform.transform.translation.y = self.y
        transform.transform.rotation.z = math.sin(half_theta)
        transform.transform.rotation.w = math.cos(half_theta)
        self.transform_broadcaster.sendTransform(transform)

if __name__ == '__main__':
    rclpy.init()
    node = DummyOdometryPublisher()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
