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
    yaml_path = LaunchConfiguration('yaml_path')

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
            PathJoinSubstitution([FindPackageShare('automated_car'), 'launch', 'demo_waypoint.launch.py'])
        ),
        launch_arguments={
            'yaml_path': yaml_path,
        }.items(),
    )

    default_yaml_path = PathJoinSubstitution(
        [FindPackageShare('automated_car'), 'config', 'waypoints_demo.yaml']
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
                description='Arguments passed to `ign gazebo` (e.g. "-r -v 4 -s").',
            ),
            DeclareLaunchArgument(
                'enable_sensors',
                default_value='false',
                description='Waypoint demo does not require sensors; enable if you want /scan or /camera/* bridged.',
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
                'yaml_path',
                default_value=default_yaml_path,
                description='Path to waypoint YAML file.',
            ),
            bringup,
            demo,
        ]
    )
