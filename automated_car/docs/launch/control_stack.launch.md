# Launch: control_stack.launch.py

## Purpose
Bring up the minimal vehicle control stack entrypoint.

Currently this launch starts:
- `mode_manager` publishing `/ackermann_cmd_raw`
- `safety_gate` publishing `/ackermann_cmd`

## Nodes
- `mode_manager`
- `safety_gate`

## Parameters
Default parameters are set in the launch file and can be overridden via standard ROS 2 launch mechanisms.

Key parameters:
- `mode`: `manual|ackermann|waypoint|lidar|lane`
- `wheelbase`, `max_steering_angle`, `max_speed`
- `cmd_vel_topic`, `ackermann_in_topic`, `waypoint_cmd_topic`, `lidar_cmd_topic`, `lane_cmd_topic`, `ackermann_out_topic`

## Usage
- `ros2 launch automated_car control_stack.launch.py`

## Expected topics
- Subscribes: `/cmd_vel`, `/ackermann_cmd_in`, `/controller/waypoint_cmd`, `/controller/lidar_cmd`, `/controller/lane_cmd`, `/ackermann_cmd_raw`, `/e_stop`
- Publishes: `/ackermann_cmd_raw`, `/ackermann_cmd`
