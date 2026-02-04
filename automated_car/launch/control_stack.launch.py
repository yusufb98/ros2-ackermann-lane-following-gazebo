from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    mode = LaunchConfiguration('mode')
    wheelbase = LaunchConfiguration('wheelbase')
    max_steering_angle = LaunchConfiguration('max_steering_angle')
    max_speed = LaunchConfiguration('max_speed')
    frame_id = LaunchConfiguration('frame_id')

    cmd_vel_topic = LaunchConfiguration('cmd_vel_topic')
    ackermann_in_topic = LaunchConfiguration('ackermann_in_topic')
    waypoint_cmd_topic = LaunchConfiguration('waypoint_cmd_topic')
    lidar_cmd_topic = LaunchConfiguration('lidar_cmd_topic')
    lane_cmd_topic = LaunchConfiguration('lane_cmd_topic')
    ackermann_out_topic = LaunchConfiguration('ackermann_out_topic')

    ackermann_cmd_raw_topic = LaunchConfiguration('ackermann_cmd_raw_topic')
    ackermann_cmd_topic = LaunchConfiguration('ackermann_cmd_topic')
    e_stop_topic = LaunchConfiguration('e_stop_topic')
    timeout_sec = LaunchConfiguration('timeout_sec')

    return LaunchDescription(
        [
            DeclareLaunchArgument('mode', default_value='manual'),
            DeclareLaunchArgument('wheelbase', default_value='0.33'),
            DeclareLaunchArgument('max_steering_angle', default_value='0.6'),
            DeclareLaunchArgument('max_speed', default_value='3.0'),
            DeclareLaunchArgument('frame_id', default_value='base_link'),
            DeclareLaunchArgument('cmd_vel_topic', default_value='/cmd_vel'),
            DeclareLaunchArgument('ackermann_in_topic', default_value='/ackermann_cmd_in'),
            DeclareLaunchArgument('waypoint_cmd_topic', default_value='/controller/waypoint_cmd'),
            DeclareLaunchArgument('lidar_cmd_topic', default_value='/controller/lidar_cmd'),
            DeclareLaunchArgument('lane_cmd_topic', default_value='/controller/lane_cmd'),
            DeclareLaunchArgument('ackermann_out_topic', default_value='/ackermann_cmd_raw'),
            DeclareLaunchArgument('ackermann_cmd_raw_topic', default_value='/ackermann_cmd_raw'),
            DeclareLaunchArgument('ackermann_cmd_topic', default_value='/ackermann_cmd'),
            DeclareLaunchArgument('e_stop_topic', default_value='/e_stop'),
            DeclareLaunchArgument('timeout_sec', default_value='0.5'),
            Node(
                package='automated_car',
                executable='mode_manager',
                name='mode_manager',
                output='screen',
                parameters=[
                    {
                        'mode': mode,
                        'wheelbase': wheelbase,
                        'max_steering_angle': max_steering_angle,
                        'max_speed': max_speed,
                        'frame_id': frame_id,
                        'cmd_vel_topic': cmd_vel_topic,
                        'ackermann_in_topic': ackermann_in_topic,
                        'waypoint_cmd_topic': waypoint_cmd_topic,
                        'lidar_cmd_topic': lidar_cmd_topic,
                        'lane_cmd_topic': lane_cmd_topic,
                        'ackermann_out_topic': ackermann_out_topic,
                    }
                ],
            ),
            Node(
                package='automated_car',
                executable='safety_gate',
                name='safety_gate',
                output='screen',
                parameters=[
                    {
                        'input_topic': ackermann_cmd_raw_topic,
                        'output_topic': ackermann_cmd_topic,
                        'e_stop_topic': e_stop_topic,
                        'timeout_sec': timeout_sec,
                        'max_steering_angle': max_steering_angle,
                        'max_speed': max_speed,
                        'zero_steering_on_stop': True,
                        'frame_id': frame_id,
                    }
                ],
            ),
        ]
    )
