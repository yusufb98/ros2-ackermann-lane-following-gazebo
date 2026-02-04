# Module: safety_gate

## Purpose
Enforce safety rules on control commands before they reach the vehicle interface.

## Inputs
- Topic: `/ackermann_cmd_raw` (`ackermann_msgs/msg/AckermannDriveStamped`)
- Topic: `/e_stop` (`std_msgs/msg/Bool`) (optional)

## Outputs
- Topic: `/ackermann_cmd` (`ackermann_msgs/msg/AckermannDriveStamped`)

## Behavior (MVP)
- If `e_stop=true` => output speed forced to 0
- If command timeout exceeded => output speed forced to 0
- Clamp speed and steering angle to configured limits

## Parameters
- `input_topic` (string, default: `/ackermann_cmd_raw`)
- `output_topic` (string, default: `/ackermann_cmd`)
- `e_stop_topic` (string, default: `/e_stop`)
- `timeout_sec` (double, default: `0.5`)
- `max_steering_angle` (double, default: `0.6`)
- `max_speed` (double, default: `3.0`)
- `zero_steering_on_stop` (bool, default: `true`)
- `frame_id` (string, default: `base_link`)
