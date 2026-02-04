# Module: ackermann_to_twist

Convert an Ackermann command (`ackermann_msgs/msg/AckermannDriveStamped`) into a Twist (`geometry_msgs/msg/Twist`).

## Purpose
Some simulators / plugins (including Ignition Gazebo Ackermann steering) take a Twist command. The project control contract uses Ackermann as the final vehicle interface (`/ackermann_cmd`). This node provides a small compatibility layer.

## Inputs
- Topic: `/ackermann_cmd` (`ackermann_msgs/msg/AckermannDriveStamped`)

## Outputs
- Topic: `/model/automated_car/cmd_vel` (`geometry_msgs/msg/Twist`) (default)

## Parameters
- `input_topic` (string, default: `/ackermann_cmd`)
- `output_topic` (string, default: `/model/automated_car/cmd_vel`)
- `wheelbase_m` (float, default: `0.30`)
- `max_yaw_rate_rad_s` (float, default: `3.0`)

## Conversion
Given speed $v$ and steering angle $\delta$:
$$
\omega = \frac{v \tan(\delta)}{L}
$$
where $L$ is wheelbase (`wheelbase_m`).
