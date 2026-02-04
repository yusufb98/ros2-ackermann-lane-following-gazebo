from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    yaml_path = LaunchConfiguration('yaml_path')
    default_yaml_path = PathJoinSubstitution(
        [FindPackageShare('automated_car'), 'config', 'waypoints_demo.yaml']
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'yaml_path',
                default_value=default_yaml_path,
                description='Path to waypoint YAML file',
            ),
            Node(
                package='automated_car',
                executable='waypoint_loader',
                name='waypoint_loader',
                output='screen',
                parameters=[{'yaml_path': yaml_path}],
            ),
            Node(
                package='automated_car',
                executable='waypoint_follower',
                name='waypoint_follower',
                output='screen',
            ),
            Node(
                package='automated_car',
                executable='mode_manager',
                name='mode_manager',
                output='screen',
                parameters=[{'mode': 'waypoint'}],
            ),
            Node(
                package='automated_car',
                executable='safety_gate',
                name='safety_gate',
                output='screen',
            ),
        ]
    )
