import shlex
import signal

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, ExecuteProcess, OpaqueFunction, RegisterEventHandler, TimerAction
from launch.event_handlers import OnShutdown
from launch.events.process import SignalProcess
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, TextSubstitution
from launch_ros.substitutions import FindPackageShare
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    world = LaunchConfiguration('world')
    spawn_name = LaunchConfiguration('spawn_name')
    gz_args_prefix = LaunchConfiguration('gz_args')
    spawn_x = LaunchConfiguration('spawn_x')
    spawn_y = LaunchConfiguration('spawn_y')
    spawn_z = LaunchConfiguration('spawn_z')

    world_path = PathJoinSubstitution([FindPackageShare('automated_car_gz'), 'worlds', world])
    model_path = PathJoinSubstitution(
        [FindPackageShare('automated_car_gz'), 'models', 'automated_car', 'model.sdf']
    )

    # ros_gz_sim expects a single `gz_args` argument (string). We pass it as a list
    # of substitutions so the world path resolves correctly.
    gz_args = [gz_args_prefix, TextSubstitution(text=' '), world_path]

    def _launch_ign(context, *args, **kwargs):
        # NOTE: We intentionally start Gazebo directly instead of including
        # ros_gz_sim's gz_sim.launch.py, because that launch file scans all
        # workspace packages and can fail if some packages are present in src/
        # but not built/installed.
        world_path_str = world_path.perform(context)
        gz_args_str = gz_args_prefix.perform(context)
        cmd = ['ign', 'gazebo'] + shlex.split(gz_args_str) + [world_path_str]

        gazebo = ExecuteProcess(cmd=cmd, name='ign_gazebo', output='screen')

        def _match_process(proc) -> bool:
            return proc == gazebo

        # Best-effort: ensure Gazebo gets a SIGINT when the launch shuts down.
        # This makes normal Ctrl+C and graceful shutdown paths more reliable.
        shutdown_handler = RegisterEventHandler(
            OnShutdown(
                on_shutdown=[
                    EmitEvent(
                        event=SignalProcess(
                            signal_number=signal.SIGINT,
                            process_matcher=_match_process,
                        )
                    )
                ]
            )
        )

        return [gazebo, shutdown_handler]

    gz_sim = OpaqueFunction(function=_launch_ign)

    spawn = Node(
        package='ros_gz_sim',
        executable='create',
        name='spawn_automated_car',
        output='screen',
        arguments=[
            '-file',
            model_path,
            '-name',
            spawn_name,
            '-allow_renaming',
            'false',
            '-x',
            spawn_x,
            '-y',
            spawn_y,
            '-z',
            spawn_z,
        ],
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
                description='Entity name for the spawned model',
            ),
            DeclareLaunchArgument(
                'gz_args',
                default_value='-r -v 4',
                description='Arguments passed to `ign gazebo` via ros_gz_sim (e.g., "-r -v 4 -s" for headless server only).',
            ),
            DeclareLaunchArgument('spawn_x', default_value='0', description='Spawn X (meters) for the vehicle.'),
            DeclareLaunchArgument('spawn_y', default_value='0', description='Spawn Y (meters) for the vehicle.'),
            DeclareLaunchArgument('spawn_z', default_value='0.1', description='Spawn Z (meters) for the vehicle.'),
            gz_sim,
            TimerAction(period=0.5, actions=[spawn]),
        ]
    )
