#!/usr/bin/env python3
"""
Launch file for single STS motor in velocity mode.

This launch file demonstrates basic usage of the STS Hardware Interface with a single motor
configured in velocity (wheel) mode. It sets up the complete ros2_control stack including:
- Robot state publisher for TF transforms
- Controller manager for hardware interface lifecycle
- Joint state broadcaster for publishing joint states
- Forward command controller for velocity commands

The launch file accepts command-line arguments for hardware configuration and supports
both real hardware and mock/simulation mode for testing without motors.

Example usage:
    ros2 launch sts_hardware_interface single_motor_velocity.launch.py serial_port:=/dev/ttyACM0
    ros2 launch sts_hardware_interface single_motor_velocity.launch.py use_mock:=true
    ros2 launch sts_hardware_interface single_motor_velocity.launch.py velocity_deadman:=0.4
"""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    """
    Generate launch description for single motor demonstration.

    Returns
    -------
    LaunchDescription
        Complete launch configuration with all nodes and parameters

    """
    # Declare arguments
    declared_arguments = []

    declared_arguments.append(
        DeclareLaunchArgument(
            'serial_port',
            default_value='/dev/ttyACM0',
            description='Serial port for STS motor communication'
        )
    )

    declared_arguments.append(
        DeclareLaunchArgument(
            'motor_id',
            default_value='1',
            description='Motor ID (1-253)'
        )
    )

    declared_arguments.append(
        DeclareLaunchArgument(
            'baud_rate',
            default_value='1000000',
            description='Serial baud rate'
        )
    )

    declared_arguments.append(
        DeclareLaunchArgument(
            'use_mock',
            default_value='false',
            description='Use mock/simulation mode (no hardware required)'
        )
    )

    declared_arguments.append(
        DeclareLaunchArgument(
            'velocity_deadman',
            default_value='0',
            description='Seconds of travel the servo keeps queued (0.2-2.0); 0 = off'
        )
    )

    # Initialize Arguments
    serial_port = LaunchConfiguration('serial_port')
    motor_id = LaunchConfiguration('motor_id')
    baud_rate = LaunchConfiguration('baud_rate')
    use_mock = LaunchConfiguration('use_mock')
    velocity_deadman = LaunchConfiguration('velocity_deadman')

    # Get URDF via xacro
    robot_description_content = Command(
        [
            PathJoinSubstitution([FindExecutable(name='xacro')]),
            ' ',
            PathJoinSubstitution(
                [FindPackageShare('sts_hardware_interface'), 'config',
                 'single_motor_velocity.urdf.xacro']
            ),
            ' ',
            'serial_port:=', serial_port,
            ' ',
            'motor_id:=', motor_id,
            ' ',
            'baud_rate:=', baud_rate,
            ' ',
            'use_mock:=', use_mock,
            ' ',
            'velocity_deadman:=', velocity_deadman,
        ]
    )
    robot_description = {
        'robot_description': ParameterValue(robot_description_content, value_type=str)
    }

    # Robot state publisher
    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='both',
        parameters=[robot_description],
    )

    # Controller configuration
    # Lyrical+ uses ForwardCommandController configs and no longer forwards the
    # controller_manager ROS args to controllers, so spawners get the YAML directly.
    lyrical_or_newer = os.environ.get('ROS_DISTRO') in ('lyrical', 'rolling')
    yaml_suffix = '_lyrical' if lyrical_or_newer else ''
    controller_config = PathJoinSubstitution(
        [FindPackageShare('sts_hardware_interface'), 'config',
         f'single_motor_velocity_controllers{yaml_suffix}.yaml']
    )
    spawner_params = ['--param-file', controller_config] if lyrical_or_newer else []

    # Controller manager
    controller_manager_node = Node(
        package='controller_manager',
        executable='ros2_control_node',
        output='both',
        parameters=[robot_description, controller_config],
    )

    # Joint state broadcaster
    joint_state_broadcaster_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'joint_state_broadcaster', '--controller-manager', '/controller_manager',
            *spawner_params,
        ],
    )

    # Velocity controller
    velocity_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'velocity_controller', '--controller-manager', '/controller_manager',
            *spawner_params,
        ],
    )

    # State interfaces broadcaster (health data for motor_diagnostics_node)
    state_interfaces_broadcaster_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'state_interfaces_broadcaster', '--controller-manager', '/controller_manager',
            *spawner_params,
        ],
    )

    nodes = [
        robot_state_publisher_node,
        controller_manager_node,
        joint_state_broadcaster_spawner,
        state_interfaces_broadcaster_spawner,
        velocity_controller_spawner,
    ]

    return LaunchDescription(declared_arguments + nodes)
