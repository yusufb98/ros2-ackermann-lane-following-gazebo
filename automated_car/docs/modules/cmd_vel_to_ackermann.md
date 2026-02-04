# Module: cmd_vel_to_ackermann

## Purpose
Convert `geometry_msgs/msg/Twist` commands on `/cmd_vel` into `ackermann_msgs/msg/AckermannDriveStamped` on `/ackermann_cmd_raw` using a simple bicycle model.

This is a compatibility layer for tools that publish `/cmd_vel` (teleop, some navigation stacks), while the internal vehicle control interface remains Ackermann.

## Responsibilities
- Subscribe to `/cmd_vel`.
- Compute steering angle using $\delta = \arctan(\frac{L \cdot \omega}{v})$.
- Clamp speed and steering to configured limits.
- Publish `/ackermann_cmd_raw`.

## Inputs
- Topic: `/cmd_vel` (`geometry_msgs/msg/Twist`)

## Outputs
- Topic: `/ackermann_cmd_raw` (`ackermann_msgs/msg/AckermannDriveStamped`)

## Parameters
- `wheelbase` (double, default: `0.33`): wheelbase length (meters)
- `max_steering_angle` (double, default: `0.6`): steering angle limit (radians)
- `max_speed` (double, default: `3.0`): speed limit (m/s)
- `frame_id` (string, default: `base_link`)
- `input_topic` (string, default: `/cmd_vel`)
- `output_topic` (string, default: `/ackermann_cmd_raw`)

## Integration
The final vehicle interface topic is expected to be `/ackermann_cmd` published by `safety_gate`.

## Notes
- If `|v|` is very small, steering is set to `0.0` to avoid numerical issues.
