# Topic: /lane/desired_lane

## Type
- `std_msgs/msg/String`

## Purpose
Select which lane center the lane follower should track.

## Semantics
- Allowed values: `left`, `right`, `center`
- Any other value is ignored by subscribers.

## Publisher(s)
- `lane_obstacle_switcher`

## Subscriber(s)
- `lane_follower`

## Notes
This topic is intended to be a high-level lane selection signal. It does not encode continuous offsets or trajectories.
