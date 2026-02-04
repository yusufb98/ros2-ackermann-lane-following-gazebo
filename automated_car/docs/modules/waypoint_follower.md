# Module: waypoint_follower

## Purpose
Follow a waypoint path and publish Ackermann commands.

## Inputs
- Topic: `/waypoints` (`nav_msgs/msg/Path`)
- Topic: `/odom` (`nav_msgs/msg/Odometry`)

## Outputs
- Topic: `/controller/waypoint_cmd` (`ackermann_msgs/msg/AckermannDriveStamped`)

## Behavior (MVP)
- Pure Pursuit style steering based on a lookahead point
- Constant speed (parameter) with steering clamp

## Parameters
- `waypoints_topic` (string, default: `/waypoints`)
- `odom_topic` (string, default: `/odom`)
- `output_topic` (string, default: `/controller/waypoint_cmd`)
- `wheelbase` (double, default: `0.33`)
- `lookahead_distance` (double, default: `1.5`)
- `target_speed` (double, default: `1.0`)
- `max_steering_angle` (double, default: `0.6`)
- `frame_id` (string, default: `base_link`)
