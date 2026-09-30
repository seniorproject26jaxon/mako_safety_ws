import os
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    urdf_path = os.path.expanduser(
        '~/mako_safety_ws/src/mako_hardware_bridge/urdf/mako_robot.urdf'
    )

    with open(urdf_path, 'r') as infp:
        robot_description_config = infp.read()

    return LaunchDescription([
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{'robot_description': robot_description_config}]
        ),
        Node(
            package='joint_state_publisher_gui',
            executable='joint_state_publisher_gui',
            name='joint_state_publisher_gui',
            output='screen'
        ),
        Node(
            package='mako_safety_core',
            executable='mako_safety_core',
            name='mako_safety_core',
            output='screen'
        ),
        Node(
            package='mako_hardware_bridge',
            executable='mako_viz_node',
            name='mako_viz_node',
            output='screen'
        ),
	Node(
	    package='mako_hardware_bridge',
	    executable='mako_drift_node',
	    name='mako_drift_node',
	    output='screen',
	),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen'
        ),
    ])
