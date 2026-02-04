# Module: mode_manager

## Purpose
Multiplex control commands into a single Ackermann command output topic.

It is designed to keep the system clean as we add multiple controllers (waypoint, lidar, lane) while always publishing a single command to the vehicle interface.

## Current behavior (implemented)
Supported modes:
- `manual`: listen to `/cmd_vel` (Twist) and internally convert it to Ackermann output
- `ackermann`: forward `/ackermann_cmd_in` directly to output
- `waypoint`: forward `/controller/waypoint_cmd`
- `lidar`: forward `/controller/lidar_cmd`
- `lane`: forward `/controller/lane_cmd`

Override rule:
- When `mode=waypoint|lane` and `enable_lidar_override=true`, recent LiDAR commands override the selected mode for `lidar_override_sec` seconds.

## Inputs
- Topic: `/cmd_vel` (`geometry_msgs/msg/Twist`) (used when `mode=manual`)
- Topic: `/ackermann_cmd_in` (`ackermann_msgs/msg/AckermannDriveStamped`) (used when `mode=ackermann`)
 - Topic: `/controller/waypoint_cmd` (`ackermann_msgs/msg/AckermannDriveStamped`) (used when `mode=waypoint`)
 - Topic: `/controller/lidar_cmd` (`ackermann_msgs/msg/AckermannDriveStamped`) (used when `mode=lidar`)
 - Topic: `/controller/lane_cmd` (`ackermann_msgs/msg/AckermannDriveStamped`) (used when `mode=lane`)

## Outputs
- Topic: `/ackermann_cmd_raw` (`ackermann_msgs/msg/AckermannDriveStamped`)
- Topic: `/mode_manager/status` (`std_msgs/msg/String`) — human-readable status line (mode + effective source + ages)

## Parameters
- `mode` (string, default: `manual`): `manual|ackermann|waypoint|lidar|lane`
- `wheelbase` (double, default: `0.33`)
- `max_steering_angle` (double, default: `0.6`)
- `max_speed` (double, default: `3.0`)
- `frame_id` (string, default: `base_link`)
- `cmd_vel_topic` (string, default: `/cmd_vel`)
- `ackermann_in_topic` (string, default: `/ackermann_cmd_in`)
- `waypoint_cmd_topic` (string, default: `/controller/waypoint_cmd`)
- `lidar_cmd_topic` (string, default: `/controller/lidar_cmd`)
- `lane_cmd_topic` (string, default: `/controller/lane_cmd`)
- `ackermann_out_topic` (string, default: `/ackermann_cmd_raw`)

Mux behavior:
- `publish_rate_hz` (double, default: `20.0`)
- `enable_lidar_override` (bool, default: `true`)
- `lidar_override_sec` (double, default: `0.25`)

Status:
- `status_topic` (string, default: `/mode_manager/status`)
- `status_rate_hz` (double, default: `2.0`)

## Notes
The final vehicle interface topic is `/ackermann_cmd` which is expected to be produced by `safety_gate`.

## Runtime switching
The `mode` parameter can be updated at runtime. Invalid values are rejected.

Quick checks:
- Configured mode: `ros2 param get /mode_manager mode`
- Live status (effective source + ages): `ros2 topic echo /mode_manager/status`
