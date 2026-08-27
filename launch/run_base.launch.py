#!/usr/bin/env python3

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    package_share = get_package_share_directory('irsl_mobile_arm')
    ros_gz_launch = os.path.join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')
    navigation_launch = os.path.join(package_share, 'launch', 'navigation.launch.py')
    mapping_launch = os.path.join(package_share, 'launch', 'mapping.launch.py')

    use_sim_time = LaunchConfiguration('use_sim_time')
    run_gazebo = LaunchConfiguration('run_gazebo')
    use_arm = LaunchConfiguration('use_arm')
    use_dummy_odom = LaunchConfiguration('use_dummy_odom')
    use_odom_trajectory = LaunchConfiguration('use_odom_trajectory')
    making_map = LaunchConfiguration('making_map')
    arm_in_gazebo = PythonExpression([
        "'", run_gazebo, "' == 'true' and '", use_arm, "' == 'true'"
    ])
    base_in_gazebo = PythonExpression([
        "'", run_gazebo, "' == 'true' and '", use_arm, "' != 'true'"
    ])

    base_description = Command([
        FindExecutable(name='xacro'), ' ',
        os.path.join(package_share, 'model', 'simple_move.urdf'),
    ])
    arm_description = Command([
        FindExecutable(name='xacro'), ' ',
        os.path.join(package_share, 'model', 'base_arm.urdf.xacro'),
    ])

    return LaunchDescription([
        DeclareLaunchArgument('run_gazebo', default_value='true'),
        DeclareLaunchArgument(
            'world', default_value=os.path.join(package_share, 'world', 'aero_shelf.world')
        ),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('use_dummy_odom', default_value='true'),
        DeclareLaunchArgument('use_odom_trajectory', default_value='true'),
        DeclareLaunchArgument('making_map', default_value='false'),
        DeclareLaunchArgument('use_arm', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('use_rosbridge', default_value='false'),
        DeclareLaunchArgument('wsaddr', default_value='localhost'),
        DeclareLaunchArgument('wsport', default_value='9909'),
        AppendEnvironmentVariable(
            'GZ_SIM_RESOURCE_PATH', os.path.join(package_share, 'gazebo_models')
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(ros_gz_launch),
            condition=IfCondition(run_gazebo),
            launch_arguments={'gz_args': ['-r ', LaunchConfiguration('world')]}.items(),
        ),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='simple_move_state_publisher',
            condition=UnlessCondition(use_arm),
            parameters=[{'robot_description': base_description, 'use_sim_time': use_sim_time}],
        ),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='base_arm_state_publisher',
            condition=IfCondition(use_arm),
            parameters=[{'robot_description': arm_description, 'use_sim_time': use_sim_time}],
        ),
        Node(
            package='ros_gz_sim',
            executable='create',
            arguments=['-name', 'simple_move', '-topic', 'robot_description'],
            condition=IfCondition(base_in_gazebo),
            output='screen',
        ),
        Node(
            package='ros_gz_sim',
            executable='create',
            arguments=['-name', 'base_arm', '-topic', 'robot_description'],
            condition=IfCondition(arm_in_gazebo),
            output='screen',
        ),
        Node(
            package='irsl_mobile_arm',
            executable='dummy_odom_node.py',
            name='dummy_odom_publisher',
            condition=IfCondition(use_dummy_odom),
            parameters=[{'use_sim_time': use_sim_time}],
            output='screen',
        ),
        Node(
            package='irsl_mobile_arm',
            executable='odom_trajectory_to_twist_server.py',
            name='omni_base_controller',
            condition=IfCondition(use_odom_trajectory),
            parameters=[{'use_sim_time': use_sim_time}],
            output='screen',
        ),
        Node(
            package='controller_manager',
            executable='spawner',
            arguments=['joint_state_broadcaster', '--controller-manager', '/controller_manager'],
            condition=IfCondition(use_arm),
            output='screen',
        ),
        Node(
            package='controller_manager',
            executable='spawner',
            arguments=['arm_controller', '--controller-manager', '/controller_manager'],
            condition=IfCondition(use_arm),
            output='screen',
        ),
        Node(
            package='controller_manager',
            executable='spawner',
            arguments=['gripper_controller', '--controller-manager', '/controller_manager'],
            condition=IfCondition(use_arm),
            output='screen',
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(navigation_launch),
            condition=UnlessCondition(making_map),
            launch_arguments={'use_sim_time': use_sim_time}.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(mapping_launch),
            condition=IfCondition(making_map),
            launch_arguments={'use_sim_time': use_sim_time}.items(),
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', os.path.join(package_share, 'config', 'simple_move.rviz')],
            condition=IfCondition(LaunchConfiguration('rviz')),
            parameters=[{'use_sim_time': use_sim_time}],
            output='screen',
        ),
        Node(
            package='rosbridge_server',
            executable='rosbridge_websocket',
            name='rosbridge_websocket',
            condition=IfCondition(LaunchConfiguration('use_rosbridge')),
            parameters=[{
                'address': LaunchConfiguration('wsaddr'),
                'port': LaunchConfiguration('wsport'),
            }],
            output='screen',
        ),
    ])