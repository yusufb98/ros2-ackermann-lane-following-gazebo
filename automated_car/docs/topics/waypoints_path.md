# Topic: /waypoints

- Type: `nav_msgs/msg/Path`
- Publisher(s): `waypoint_loader` (planned)
- Subscriber(s): `waypoint_follower`

## Semantics
Global waypoint path for the controller.

Assumption (MVP): `/waypoints` and `/odom` are in the same frame.
