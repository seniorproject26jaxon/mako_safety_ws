import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
import xacro

def generate_launch_description():
    pkg_share = get_package_share_directory('mako_hardware_bridge')
    
    # Process URDF Xacro
    xacro_file = os.path.join(pkg_share, 'urdf', 'mako_arm.urdf.xacro')
    robot_description_config = xacro.process_file(xacro_file)
    robot_description = {'robot_description': robot_description_config.toxml()}

    # Robot State Publisher Node
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[robot_description]
    )

    # Joint State Publisher GUI (Sliding joint controls)
    joint_state_publisher_gui = Node(
        package='joint_state_publisher_gui',
        executable='joint_state_publisher_gui',
        name='joint_state_publisher_gui'
    )

    # Watchdog Node
    watchdog_node = Node(
        package='mako_hardware_bridge',
        executable='esp32_watchdog_node',
        name='esp32_watchdog_node',
        output='screen'
    )

    # Visualization Node
    viz_node = Node(
        package='mako_hardware_bridge',
        executable='mako_viz_node',
        name='mako_viz_node',
        output='screen'
    )

    # RViz2 Node
    rviz_config_path = os.path.join(pkg_share, 'mako_safety_view.rviz')
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config_path],
        output='screen'
    )

    return LaunchDescription([
        robot_state_publisher,
        joint_state_publisher_gui,
        watchdog_node,
        viz_node,
        rviz_node
    ])
