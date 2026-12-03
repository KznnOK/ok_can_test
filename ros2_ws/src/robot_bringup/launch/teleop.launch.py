"""joy_node, teleop_node, omni_drive_node, can_bridge_node をまとめて起動する（仕様書 §7）。

パラメータはすべて robot_bringup/config/params.yaml から読む。
別の yaml を使うとき：ros2 launch robot_bringup teleop.launch.py params_file:=/path/to/params.yaml
"""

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
        Node(package='joy', executable='joy_node', name='joy_node',
             parameters=[params], output='screen'),
        Node(package='robot_teleop', executable='teleop_node', name='teleop_node',
             parameters=[params], output='screen'),
        Node(package='omni_drive', executable='omni_drive_node', name='omni_drive_node',
             parameters=[params], output='screen'),
        Node(package='can_bridge', executable='can_bridge_node', name='can_bridge_node',
             parameters=[params], output='screen'),
    ])
