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
    spawn_x = LaunchConfiguration('spawn_x')
    spawn_y = LaunchConfiguration('spawn_y')
    spawn_z = LaunchConfiguration('spawn_z')

    # Forwarded demo args
    tuning = LaunchConfiguration('tuning')
    debug = LaunchConfiguration('debug')
    debug_period_sec = LaunchConfiguration('debug_period_sec')
    use_lidar_override = LaunchConfiguration('use_lidar_override')
    lidar_override_sec = LaunchConfiguration('lidar_override_sec')
    use_lidar_speed_cap = LaunchConfiguration('use_lidar_speed_cap')
    lidar_speed_cap_sec = LaunchConfiguration('lidar_speed_cap_sec')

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
            'spawn_x': spawn_x,
            'spawn_y': spawn_y,
            'spawn_z': spawn_z,
        }.items(),
    )

    demo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare('automated_car'), 'launch', 'demo_lane.launch.py'])
        ),
        launch_arguments={
            'tuning': tuning,
            'debug': debug,
            'debug_period_sec': debug_period_sec,
            'use_lidar_override': use_lidar_override,
            'lidar_override_sec': lidar_override_sec,
            'use_lidar_speed_cap': use_lidar_speed_cap,
            'lidar_speed_cap_sec': lidar_speed_cap_sec,
        }.items(),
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
            DeclareLaunchArgument('spawn_x', default_value='2', description='Spawn X (meters) for the vehicle.'),
            DeclareLaunchArgument(
                'spawn_y',
                default_value='-0.35',
                description='Spawn Y (meters) for the vehicle (start in right lane).',
            ),
            DeclareLaunchArgument('spawn_z', default_value='0.20', description='Spawn Z (meters) for the vehicle.'),
            DeclareLaunchArgument(
                'gz_args',
                default_value='-r -v 4',
                description='Arguments passed to `ign gazebo`. For headless camera, add "-s --headless-rendering".',
            ),
            DeclareLaunchArgument(
                'enable_sensors',
                default_value='true',
                description='Lane demo requires /camera/* bridge; keep true.',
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
            DeclareLaunchArgument(
                'tuning',
                default_value='v2',
                description='Lane follower tuning preset forwarded to automated_car demo.',
            ),
            DeclareLaunchArgument(
                'debug',
                default_value='false',
                description='Enable debug logging in controllers (forwarded).',
            ),
            DeclareLaunchArgument(
                'debug_period_sec',
                default_value='0.5',
                description='Min seconds between debug prints (forwarded).',
            ),
            DeclareLaunchArgument(
                'use_lidar_override',
                default_value='false',
                description='Enable LIDAR steering override (forwarded).',
            ),
            DeclareLaunchArgument(
                'lidar_override_sec',
                default_value='0.20',
                description='Seconds to keep LIDAR override after last cmd (forwarded).',
            ),
            DeclareLaunchArgument(
                'use_lidar_speed_cap',
                default_value='true',
                description='Enable LIDAR speed cap fusion (forwarded).',
            ),
            DeclareLaunchArgument(
                'lidar_speed_cap_sec',
                default_value='0.50',
                description='Seconds to apply LIDAR speed cap after last cmd (forwarded).',
            ),
            bringup,
            demo,
        ]
    )
