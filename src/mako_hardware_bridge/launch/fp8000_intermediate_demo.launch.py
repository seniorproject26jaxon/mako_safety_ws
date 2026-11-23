"""Launch the experimental FP8000 intermediate demonstration."""

import os
from pathlib import Path

from ament_index_python.packages import (
    get_package_prefix,
    get_package_share_directory,
)
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    package_dir = Path(get_package_share_directory('mako_hardware_bridge'))

    rviz_config = str(
        package_dir / 'config' / 'fp8000_intermediate_demo.rviz'
    )

    venv_python = os.path.expanduser('~/osteofides_venv/bin/python')

    default_log_path = (
        '/mnt/c/Users/MIMah/Documents/FAU/'
        'EGN 495 - Engineering Design/Stryker/'
        'FROMSNEHAL AKA Stryker USB/Camera_software/'
        'ols_3_3-3.3/genloc_consumer/log/pose_log.txt'
    )

    actions = [
        DeclareLaunchArgument(
            'log_path',
            default_value=default_log_path,
            description='Windows-mounted FP8000 pose log',
        ),
        LogInfo(msg='Starting experimental FP8000 intermediate demo'),
        Node(
            package='mako_hardware_bridge',
            executable='fp8000_live_node',
            output='screen',
            parameters=[{'log_path': LaunchConfiguration('log_path')}],
        ),
        Node(
            package='mako_hardware_bridge',
            executable='fp8000_live_femur_node',
            output='screen',
        ),
        Node(
            package='mako_hardware_bridge',
            executable='fp8000_registration_test_node',
            output='screen',
        ),
        Node(
            package='mako_safety_core',
            executable='fp8000_proximity_warning_node',
            output='screen',
        ),
        Node(
            package='mako_safety_core',
            executable='fp8000_proximity_state_marker_node',
            output='screen',
        ),
        Node(
            package='mako_safety_core',
            executable='deterministic_constraint_evaluator_node',
            output='screen',
        ),
        Node(
            package='mako_hardware_bridge',
            executable='fp8000_resection_plane_node',
            output='screen',
        ),
    ]

    for executable in (
        'fp8000_surface_distance_node',
        'fp8000_corridor_evaluator_node',
    ):
        script = str(
            Path(get_package_prefix('mako_hardware_bridge'))
            / 'lib'
            / 'mako_hardware_bridge'
            / executable
        )

        actions.append(
            ExecuteProcess(
                cmd=[venv_python, script],
                name=executable,
                output='screen',
            )
        )

    actions.append(
        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', rviz_config],
            output='screen',
        )
    )

    return LaunchDescription(actions)
