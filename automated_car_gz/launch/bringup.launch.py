from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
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

    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare('automated_car_gz'), 'launch', 'sim.launch.py'])
        ),
        launch_arguments={
            'world': world,
            'spawn_name': spawn_name,
            'gz_args': gz_args,
            'spawn_x': spawn_x,
            'spawn_y': spawn_y,
            'spawn_z': spawn_z,
        }.items(),
    )

    def _create_bridge_nodes(context, *args, **kwargs):
        spawn_name_str = spawn_name.perform(context)

        # Bridge Twist commands and odometry.
        # Note: Gazebo transport types use ignition.msgs.* in Humble ros_gz.
        bridge = Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='ros_gz_bridge',
            output='screen',
            arguments=[
                '/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock',
                f'/model/{spawn_name_str}/cmd_vel@geometry_msgs/msg/Twist]ignition.msgs.Twist',
                f'/model/{spawn_name_str}/odometry@nav_msgs/msg/Odometry[ignition.msgs.Odometry',
            ],
            ros_arguments=[
                '--ros-args',
                '-r',
                f'/model/{spawn_name_str}/odometry:=/odom',
            ],
        )

        sensor_bridge = Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='ros_gz_bridge_sensors',
            output='screen',
            arguments=[
                f'/model/{spawn_name_str}/scan@sensor_msgs/msg/LaserScan[ignition.msgs.LaserScan',
                f'/model/{spawn_name_str}/camera/image@sensor_msgs/msg/Image[ignition.msgs.Image',
                f'/model/{spawn_name_str}/camera/camera_info@sensor_msgs/msg/CameraInfo[ignition.msgs.CameraInfo',
            ],
            ros_arguments=[
                '--ros-args',
                '-r',
                f'/model/{spawn_name_str}/scan:=/scan',
                '-r',
                f'/model/{spawn_name_str}/camera/image:=/camera/image_raw',
                '-r',
                f'/model/{spawn_name_str}/camera/camera_info:=/camera/camera_info',
            ],
            condition=IfCondition(enable_sensors),
        )

        # Convert the project's final vehicle interface (/ackermann_cmd) into the
        # Twist command expected by the Gazebo Ackermann steering system.
        ackermann_to_twist = Node(
            package='automated_car',
            executable='ackermann_to_twist',
            name='ackermann_to_twist',
            output='screen',
            parameters=[
                {
                    'input_topic': '/ackermann_cmd',
                    'output_topic': f'/model/{spawn_name_str}/cmd_vel',
                    'wheelbase_m': wheelbase_m,
                    'max_yaw_rate_rad_s': max_yaw_rate_rad_s,
                }
            ],
        )

        return [bridge, sensor_bridge, ackermann_to_twist]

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
                description='Entity name for the spawned model (must match model.sdf topic paths unless you update bridges).',
            ),
            DeclareLaunchArgument('spawn_x', default_value='0', description='Spawn X (meters) for the vehicle.'),
            DeclareLaunchArgument('spawn_y', default_value='0', description='Spawn Y (meters) for the vehicle.'),
            DeclareLaunchArgument('spawn_z', default_value='0.1', description='Spawn Z (meters) for the vehicle.'),
            DeclareLaunchArgument(
                'gz_args',
                default_value='-r -v 4',
                description='Arguments passed to `ign gazebo` via ros_gz_sim (e.g., "-r -v 4 -s" for headless).',
            ),
            DeclareLaunchArgument(
                'enable_sensors',
                default_value='true',
                description='If true, start ros_gz_bridge bridges for /scan and /camera/* topics.',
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
            sim,
            OpaqueFunction(function=_create_bridge_nodes),
        ]
    )
