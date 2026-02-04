from __future__ import annotations

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.actions import ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    pkg_share = get_package_share_directory('automated_car')
    rviz_config = os.path.join(pkg_share, 'rviz', 'automated_car_monitor.rviz')
    mapper_params = os.path.join(pkg_share, 'config', 'occupancy_grid_mapper.yaml')

    # In Gazebo Sim, frames are typically namespaced by the model name.
    # Keep this aligned with the `automated_car_gz` model instance.
    base_frame = 'automated_car/base_link'
    lidar_frame = 'automated_car/lidar_link'
    camera_frame = 'automated_car/camera_link'
    odom_frame = 'automated_car/odom'

    # Gazebo sensors may publish message headers with a sensor-scoped frame id
    # (e.g. <link>/<sensor>). Provide TF for those frames too.
    lidar_sensor_frame = f'{lidar_frame}/lidar'
    camera_sensor_frame = f'{camera_frame}/camera'

    use_sim_time = LaunchConfiguration('use_sim_time')
    enable_status_echo = LaunchConfiguration('enable_status_echo')
    enable_mapper = LaunchConfiguration('enable_mapper')

    # Static transforms for sensors relative to base_link (match automated_car_gz model.sdf)
    lidar_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='tf_base_to_lidar',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
        arguments=[
            '--x', '0.23', '--y', '0', '--z', '0.07',
            '--roll', '0', '--pitch', '0', '--yaw', '0',
            '--frame-id', base_frame, '--child-frame-id', lidar_frame,
        ],
    )

    camera_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='tf_base_to_camera',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
        arguments=[
            '--x', '0.25', '--y', '0', '--z', '0.07',
            '--roll', '0', '--pitch', '0', '--yaw', '0',
            '--frame-id', base_frame, '--child-frame-id', camera_frame,
        ],
    )

    lidar_sensor_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='tf_lidar_link_to_lidar_sensor',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
        arguments=[
            '--x', '0', '--y', '0', '--z', '0',
            '--roll', '0', '--pitch', '0', '--yaw', '0',
            '--frame-id', lidar_frame, '--child-frame-id', lidar_sensor_frame,
        ],
    )

    camera_sensor_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='tf_camera_link_to_camera_sensor',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
        arguments=[
            '--x', '0', '--y', '0', '--z', '0',
            '--roll', '0', '--pitch', '0.55', '--yaw', '0',
            '--frame-id', camera_frame, '--child-frame-id', camera_sensor_frame,
        ],
    )

    odom_tf = Node(
        package='automated_car',
        executable='odom_tf_broadcaster',
        name='odom_tf_broadcaster',
        output='screen',
        parameters=[
            {'use_sim_time': use_sim_time},
            {'parent_frame': odom_frame},
            {'child_frame': base_frame},
        ],
    )

    car_marker = Node(
        package='automated_car',
        executable='rviz_car_marker',
        name='rviz_car_marker',
        output='screen',
        parameters=[
            {'use_sim_time': use_sim_time},
            {'frame_id': odom_frame},
        ],
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
        arguments=['-d', rviz_config],
    )

    occupancy_mapper = Node(
        condition=IfCondition(enable_mapper),
        package='automated_car',
        executable='occupancy_grid_mapper',
        name='occupancy_grid_mapper',
        output='screen',
        parameters=[
            {'use_sim_time': use_sim_time},
            mapper_params,
            {'map_frame': odom_frame},
        ],
    )

    status_echo = ExecuteProcess(
        condition=IfCondition(enable_status_echo),
        cmd=['ros2', 'topic', 'echo', '/mode_manager/status'],
        output='screen',
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument('use_sim_time', default_value='true'),
            DeclareLaunchArgument('enable_status_echo', default_value='false'),
            DeclareLaunchArgument(
                'enable_mapper',
                default_value='false',
                description='If true, publish an occupancy grid map on /map from /scan using TF.',
            ),
            lidar_tf,
            camera_tf,
            lidar_sensor_tf,
            camera_sensor_tf,
            odom_tf,
            car_marker,
            occupancy_mapper,
            rviz,
            status_echo,
        ]
    )
