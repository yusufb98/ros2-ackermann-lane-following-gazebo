from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription([
        Node(
            package='automated_car',
            executable='simple_publisher',
            name='simple_publisher',
            output='screen',
        ),
    ])
