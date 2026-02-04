from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        [
            Node(
                package='automated_car',
                executable='lidar_avoidance',
                name='lidar_avoidance',
                output='screen',
                parameters=[
                    {
                        # In this simple sim model, the LiDAR can see parts of
                        # the vehicle at wider angles.
                        # Narrow the sector for the demo so it drives forward in an empty world.
                        'front_sector_deg': 20.0,
                        'min_valid_range': 0.35,
                    }
                ],
            ),
            Node(
                package='automated_car',
                executable='mode_manager',
                name='mode_manager',
                output='screen',
                parameters=[{'mode': 'lidar'}],
            ),
            Node(
                package='automated_car',
                executable='safety_gate',
                name='safety_gate',
                output='screen',
            ),
        ]
    )
