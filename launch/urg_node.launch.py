#!/usr/bin/env python3

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('ip_address', default_value='192.168.0.10'),
        DeclareLaunchArgument('angle_min', default_value='-1.57'),
        DeclareLaunchArgument('angle_max', default_value='1.57'),
        DeclareLaunchArgument('frame_id', default_value='base_laser_link'),
        Node(
            package='urg_node',
            executable='urg_node_driver',
            name='urg_node',
            output='screen',
            parameters=[{
                'ip_address': LaunchConfiguration('ip_address'),
                'frame_id': LaunchConfiguration('frame_id'),
                'angle_min': LaunchConfiguration('angle_min'),
                'angle_max': LaunchConfiguration('angle_max'),
                'calibrate_time': False,
                'publish_intensity': False,
                'publish_multiecho': False,
            }],
        ),
    ])