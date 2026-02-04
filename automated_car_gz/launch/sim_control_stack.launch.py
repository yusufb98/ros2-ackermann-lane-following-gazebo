from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    # Gazebo bringup args
    world = LaunchConfiguration('world')
    spawn_name = LaunchConfiguration('spawn_name')
    gz_args = LaunchConfiguration('gz_args')
    enable_sensors = LaunchConfiguration('enable_sensors')

    # Control stack args
    mode = LaunchConfiguration('mode')
    wheelbase = LaunchConfiguration('wheelbase')
    max_steering_angle = LaunchConfiguration('max_steering_angle')
    max_speed = LaunchConfiguration('max_speed')

    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare('automated_car_gz'), 'launch', 'bringup.launch.py'])
        ),
        launch_arguments={
            'world': world,
            'spawn_name': spawn_name,
            'gz_args': gz_args,
            'enable_sensors': enable_sensors,
        }.items(),
    )

    control_stack = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare('automated_car'), 'launch', 'control_stack.launch.py'])
        ),
        launch_arguments={
            'mode': mode,
            # Keep these consistent with model.sdf and ackermann_to_twist.
            'wheelbase': wheelbase,
            'max_steering_angle': max_steering_angle,
            'max_speed': max_speed,
        }.items(),
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument('world', default_value='empty.sdf'),
            DeclareLaunchArgument('spawn_name', default_value='automated_car'),
            DeclareLaunchArgument('gz_args', default_value='-r -v 4'),
            DeclareLaunchArgument('enable_sensors', default_value='true'),
            DeclareLaunchArgument('mode', default_value='manual'),
            DeclareLaunchArgument('wheelbase', default_value='0.30'),
            DeclareLaunchArgument('max_steering_angle', default_value='0.6'),
            DeclareLaunchArgument('max_speed', default_value='3.0'),
            sim,
            control_stack,
        ]
    )
