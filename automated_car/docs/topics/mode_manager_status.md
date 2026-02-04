# Topic: /mode_manager/status

- Type: `std_msgs/msg/String`
- Publisher(s): `mode_manager`
- Subscriber(s): (optional; for debugging / dashboards)

## Purpose
Expose the current selected control mode and the effective source used to produce `/ackermann_cmd_raw`.

This is useful to verify whether LiDAR override is currently active while running `mode=lane` or `mode=waypoint`.

## Format
A single human-readable line intended for `ros2 topic echo`, for example:

- `mode=lane effective=lane lidar_override=0 age_cmd_vel=- age_ackermann_in=- age_waypoint=- age_lidar=1.20 age_lane=0.05`

Fields:
- `mode`: configured mode parameter on `mode_manager`
- `effective`: the effective source (`manual|ackermann|waypoint|lidar|lane|lidar_override`)
- `lidar_override`: `1` if override currently active, else `0`
- `age_*`: seconds since last message received for that input, or `-` if never seen

## Usage
- `ros2 topic echo /mode_manager/status`
- `ros2 param get /mode_manager mode`
