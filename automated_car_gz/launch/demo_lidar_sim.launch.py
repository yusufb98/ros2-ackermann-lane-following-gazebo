from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    world = LaunchConfiguration('world')
    spawn_name = LaunchConfiguration('spawn_name')
    gz_args = LaunchConfiguration('gz_args')
    enable_sensors = LaunchConfiguration('enable_sensors')
    wheelbase_m = LaunchConfiguration('wheelbase_m')
    max_yaw_rate_rad_s = LaunchConfiguration('max_yaw_rate_rad_s')

    bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare('automated_car_gz'), 'launch', 'bringup.launch.py'])
        ),
        launch_arguments={
            'world': world,
            'spawn_name': spawn_name,
            'gz_args': gz_args,
            'enable_sensors': enable_sensors,
            'wheelbase_m': wheelbase_m,
            'max_yaw_rate_rad_s': max_yaw_rate_rad_s,
        }.items(),
    )

    demo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare('automated_car'), 'launch', 'demo_lidar.launch.py'])
        )
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                'world',
                    default_value='track_2lane.sdf',
                description='World file name under automated_car_gz/worlds',
            ),
            DeclareLaunchArgument(
                'spawn_name',
                default_value='automated_car',
                description='Entity name for the spawned model.',
            ),
            DeclareLaunchArgument(
                'gz_args',
                default_value='-r -v 4',
                description='Arguments passed to `ign gazebo`. For headless sensors, add "-s --headless-rendering".',
            ),
            DeclareLaunchArgument(
                'enable_sensors',
                default_value='true',
                description='LiDAR demo requires /scan bridge; keep true.',
            ),
            DeclareLaunchArgument(
                'wheelbase_m',
                default_value='0.30',
                description='Wheelbase in meters for ackermann_to_twist conversion.',
            ),
            DeclareLaunchArgument(
                'max_yaw_rate_rad_s',
                default_value='3.0',
                description='Max yaw rate clamp (rad/s) for ackermann_to_twist conversion.',
            ),
            bringup,
            demo,
        ]
    )
