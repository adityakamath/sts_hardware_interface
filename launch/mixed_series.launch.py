#!/usr/bin/env python3
"""
Launch one STS and one HLS servo on the same bus, both in position mode.

WARNING: position mode stores the joint limits in each servo's EEPROM angle limits. Set
sts_min/sts_max and hls_min/hls_max to the real range of your mechanism.

Example usage:
    ros2 launch feetech_hardware_interface mixed_series.launch.py sts_id:=3 hls_id:=1
    ros2 launch feetech_hardware_interface mixed_series.launch.py use_mock:=true
"""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


ARGUMENTS = [
    ('serial_port', '/dev/ttyACM0', 'Serial port of the servo bus'),
    ('baud_rate', '1000000', 'Serial baud rate'),
    ('use_mock', 'false', 'Run without hardware'),
    ('sts_id', '2', 'Motor ID of the STS servo'),
    ('sts_min', '-1.5', 'STS joint lower limit in rad'),
    ('sts_max', '1.5', 'STS joint upper limit in rad'),
    ('hls_id', '1', 'Motor ID of the HLS servo'),
    ('hls_min', '-1.5', 'HLS joint lower limit in rad'),
    ('hls_max', '1.5', 'HLS joint upper limit in rad'),
    ('current_limit', '2.0', 'Current limit of the HLS servo in A'),
]


def launch_setup(context):
    """Build the nodes."""
    command = [
        PathJoinSubstitution([FindExecutable(name='xacro')]), ' ',
        PathJoinSubstitution(
            [FindPackageShare('feetech_hardware_interface'), 'config', 'mixed_series.urdf.xacro']
        ),
    ]
    for name, _, _ in ARGUMENTS:
        command += [f' {name}:=', LaunchConfiguration(name)]
    robot_description = {
        'robot_description': ParameterValue(Command(command), value_type=str)
    }

    # Lyrical+ uses ForwardCommandController configs and no longer forwards the
    # controller_manager ROS args to controllers, so spawners get the YAML directly.
    lyrical_or_newer = os.environ.get('ROS_DISTRO') in ('lyrical', 'rolling')
    yaml_suffix = '_lyrical' if lyrical_or_newer else ''
    controller_config = PathJoinSubstitution(
        [FindPackageShare('feetech_hardware_interface'), 'config',
         f'mixed_series_controllers{yaml_suffix}.yaml']
    )
    spawner_params = ['--param-file', controller_config] if lyrical_or_newer else []

    nodes = [
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             output='both', parameters=[robot_description]),
        Node(package='controller_manager', executable='ros2_control_node',
             output='both', parameters=[robot_description, controller_config]),
    ]
    for name in ('joint_state_broadcaster', 'state_interfaces_broadcaster', 'arm_controller'):
        nodes.append(Node(
            package='controller_manager', executable='spawner',
            arguments=[name, '--controller-manager', '/controller_manager', *spawner_params]))
    return nodes


def generate_launch_description():
    """
    Generate the launch description for one STS and one HLS servo.

    Returns
    -------
    LaunchDescription
        The launch arguments and a function that builds the nodes

    """
    arguments = [
        DeclareLaunchArgument(name, default_value=default, description=text)
        for name, default, text in ARGUMENTS
    ]
    return LaunchDescription(arguments + [OpaqueFunction(function=launch_setup)])
