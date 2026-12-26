#!/usr/bin/env python3
r"""
Launch file for single HLS motor in constant current, i.e. torque (Mode 2) mode.

Controllers of the single_motor_pwm example (pwm_controller).
WARNING: the shaft turns freely in this mode. Secure the servo and keep the shaft clear.

Example usage:
    ros2 launch feetech_hardware_interface single_hls_motor_current.launch.py
    ros2 launch feetech_hardware_interface single_hls_motor_current.launch.py use_mock:=true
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
    Generate launch description for single motor PWM mode demonstration.

    Returns
    -------
    LaunchDescription
        Complete launch configuration with all nodes and parameters

    """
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
            'max_effort',
            default_value='1.0',
            description=(
                'Maximum allowed PWM duty cycle in (0.0, 1.0]. '
                'Acts as a safety cap — commands above this value are clamped.'
            )
        )
    )

    declared_arguments.append(
        DeclareLaunchArgument(
            'current_limit',
            default_value='2.0',
            description='Current limit in A (full scale in current mode)'
        )
    )

    declared_arguments.append(
        DeclareLaunchArgument(
            'max_velocity',
            default_value='3.14',
            description='Speed in rad/s above which the drive is cut'
        )
    )

    # Initialize Arguments
    serial_port = LaunchConfiguration('serial_port')
    motor_id = LaunchConfiguration('motor_id')
    baud_rate = LaunchConfiguration('baud_rate')
    use_mock = LaunchConfiguration('use_mock')
    max_velocity = LaunchConfiguration('max_velocity')
    current_limit = LaunchConfiguration('current_limit')
    max_effort = LaunchConfiguration('max_effort')

    # Get URDF via xacro
    robot_description_content = Command(
        [
            PathJoinSubstitution([FindExecutable(name='xacro')]),
            ' ',
            PathJoinSubstitution(
                [FindPackageShare('feetech_hardware_interface'), 'config',
                 'single_hls_motor_current.urdf.xacro']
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
            'max_velocity:=', max_velocity,
            ' ',
            'current_limit:=', current_limit,
            ' ',
            'max_effort:=', max_effort,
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
        [FindPackageShare('feetech_hardware_interface'), 'config',
         f'single_motor_pwm_controllers{yaml_suffix}.yaml']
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

    # PWM effort controller (Mode 2)
    pwm_controller_spawner = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'pwm_controller', '--controller-manager', '/controller_manager',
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
        pwm_controller_spawner,
    ]

    return LaunchDescription(declared_arguments + nodes)
