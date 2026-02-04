# Topic: /ackermann_cmd_in

- Type: `ackermann_msgs/msg/AckermannDriveStamped`
- Publisher(s): planners/controllers (waypoint/lidar/lane) (planned)
- Subscriber(s): `mode_manager` (when `mode=ackermann`)

## Semantics
Ackermann command input topic used by `mode_manager` as an alternate source.

This allows external controllers to provide an Ackermann command directly, bypassing `/cmd_vel` conversion.
