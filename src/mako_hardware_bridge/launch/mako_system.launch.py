import os
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    rviz_config = os.path.expanduser('~/mako_safety_ws/src/mako_hardware_bridge/mako_safety_view.rviz')

    return LaunchDescription([
        Node(
            package='mako_hardware_bridge',
            executable='esp32_watchdog_node',
            name='esp32_watchdog'
        ),
        Node(
            package='mako_hardware_bridge',
            executable='mako_viz_node',
            name='mako_viz'
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            arguments=['-d', rviz_config]
        )
    ])
