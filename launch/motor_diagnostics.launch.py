#!/usr/bin/env python3
"""
Launch diagnostics node for STS motors (standalone or with hardware interface).

This launch file starts the motor_diagnostics_node with the default config.

Example usage:
    ros2 launch feetech_hardware_interface motor_diagnostics.launch.py
    ros2 launch feetech_hardware_interface motor_diagnostics.launch.py \
        config_file:=/path/to/custom.yaml
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    """Launch the motor diagnostics node with a configurable parameter file."""
    declared_arguments = [
        DeclareLaunchArgument(
            'config_file',
            default_value=PathJoinSubstitution([
                FindPackageShare('feetech_hardware_interface'),
                'config', 'motor_diagnostics_config.yaml'
            ]),
            description='Path to diagnostics config YAML'
        ),
        DeclareLaunchArgument(
            'frame_prefix',
            default_value='',
            description='Diagnostics header frame prefix, e.g. robot1/ (<prefix>base_link)'
        ),
    ]

    config_file = LaunchConfiguration('config_file')

    diagnostics_node = Node(
        package='feetech_hardware_interface',
        executable='motor_diagnostics_node',
        name='motor_diagnostics_node',
        output='screen',
        parameters=[config_file, {'frame_id': [LaunchConfiguration('frame_prefix'), 'base_link']}],
    )

    return LaunchDescription(declared_arguments + [diagnostics_node])
