from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    planned_path = LaunchConfiguration('planned_path_xyz')

    return LaunchDescription([
        DeclareLaunchArgument(
            'planned_path_xyz',
            default_value='[0.495, 0.2, 0.1, 0.505, 0.2, 0.1]',
            description='Flattened XYZ coordinates of the planned trajectory',
        ),

        Node(
            package='mako_perception',
            executable='mock_pose_publisher',
            name='mock_pose_publisher',
            output='screen',
        ),

        Node(
            package='mako_safety_core',
            executable='geometric_safety_monitor_node',
            name='geometric_safety_monitor_node',
            output='screen',
            parameters=[{
                'planned_path_xyz': planned_path,
            }],
        ),
    ])
