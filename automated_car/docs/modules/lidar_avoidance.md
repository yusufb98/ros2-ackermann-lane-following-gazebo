# Module: lidar_avoidance

## Purpose
Produce simple obstacle avoidance commands from a 2D LiDAR scan.

## Inputs
- Topic: `/scan` (`sensor_msgs/msg/LaserScan`)

## Outputs
- Topic: `/controller/lidar_cmd` (`ackermann_msgs/msg/AckermannDriveStamped`)

## Behavior (MVP)
- Look at a front sector; if too close => slow down and steer away from the closer side.

## Notes
- When used together with `mode_manager` LiDAR override, it's usually best to publish
	only when an obstacle is close enough to require slowing/stopping. Otherwise the
	override will be active all the time and the lane controller will never drive.

## Parameters
- `scan_topic` (string, default: `/scan`)
- `output_topic` (string, default: `/controller/lidar_cmd`)
- `front_sector_deg` (double, default: `60.0`)
- `stop_distance` (double, default: `0.6`)
- `slow_distance` (double, default: `1.2`)
- `min_valid_range` (double, default: `0.25`) (ignore returns closer than this, useful to reduce self-hits)
- `max_steering_angle` (double, default: `0.6`)
- `max_speed` (double, default: `2.0`)
- `frame_id` (string, default: `base_link`)
- `publish_when_clear` (bool, default: `false`) (if `false`, publishes only when
	`front_min <= slow_distance` so override engages only near obstacles)
