#!/usr/bin/env python3

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    package_share = get_package_share_directory('irsl_mobile_arm')
    return LaunchDescription([
        DeclareLaunchArgument('making_map', default_value='true'),
        DeclareLaunchArgument('use_joy', default_value='false'),
        DeclareLaunchArgument('use_usbcam', default_value='true'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(package_share, 'launch', 'run_base.launch.py')),
            launch_arguments={
                'run_gazebo': 'false',
                'use_dummy_odom': 'true',
                'making_map': LaunchConfiguration('making_map'),
            }.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(package_share, 'launch', 'urg_node.launch.py')),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(package_share, 'launch', 'joy.launch.py')),
            condition=IfCondition(LaunchConfiguration('use_joy')),
        ),
        Node(
            package='usb_cam',
            executable='usb_cam_node_exe',
            name='usb_cam',
            condition=IfCondition(LaunchConfiguration('use_usbcam')),
            output='screen',
        ),
    ])