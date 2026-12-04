"""Bluetooth DS4 (UDP) + IMU (UDP) を使って操縦者視点 teleop + omni_drive + can_bridge を起動する。"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_params = os.path.join(
        get_package_share_directory('robot_bringup'), 'config', 'params.yaml')
    params = LaunchConfiguration('params_file')

    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=default_params),
        Node(package='udp_joy_bridge', executable='udp_joy_node', name='udp_joy_node',
             parameters=[params], output='screen'),
        Node(package='udp_joy_bridge', executable='udp_imu_node', name='udp_imu_node',
             parameters=[params], output='screen'),
        Node(package='robot_teleop', executable='teleop_node', name='teleop_node',
             parameters=[params], output='screen'),
        Node(package='omni_drive', executable='omni_drive_node', name='omni_drive_node',
             parameters=[params], output='screen'),
        Node(package='can_bridge', executable='can_bridge_node', name='can_bridge_node',
             parameters=[params], output='screen'),
    ])
