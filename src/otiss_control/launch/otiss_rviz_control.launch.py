#!/usr/bin/env python3
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.substitutions import Command, FindExecutable
from launch_ros.actions import Node


def generate_launch_description():
    description_share = get_package_share_directory('otiss_description')
    urdf_xacro = os.path.join(description_share, 'urdf', 'otiss.urdf.xacro')

    robot_description = Command([
        FindExecutable(name='xacro'),
        ' ',
        urdf_xacro
    ])

    ik_params = {
        'wheel_radius': 0.05,
        'steer_joint_names': ['steer_joint_0', 'steer_joint_1', 'steer_joint_2'],
        'wheel_joint_names': ['wheel_joint_0', 'wheel_joint_1', 'wheel_joint_2'],
        'steer_signs': [1, 1, 1],
        'wheel_signs': [1, 1, 1],
        'steer_offsets': [1.5708, 1.5708, 1.5708],
        'module0_x': 0.200,
        'module0_y': 0.000,
        'module1_x': -0.100,
        'module1_y': 0.1732,
        'module2_x': -0.100,
        'module2_y': -0.1732,
        'publish_rate': 50.0,
    }

    return LaunchDescription([
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{
                'robot_description': robot_description
            }]
        ),
        Node(
            package='otiss_control',
            executable='fake_odometry',
            name='fake_odometry',
            output='screen',
            parameters=[{
                'publish_rate': 50.0,
                'odom_frame': 'odom',
                'base_frame': 'base_link',
            }]
        ),
        Node(
            package='otiss_control',
            executable='three_wheel_ik',
            name='three_wheel_ik',
            output='screen',
            parameters=[ik_params]
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen'
        ),
    ])
