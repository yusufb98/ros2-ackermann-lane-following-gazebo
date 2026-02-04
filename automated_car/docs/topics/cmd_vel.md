# Topic: /cmd_vel

- Type: `geometry_msgs/msg/Twist`
- Publisher(s): teleop tools, navigation stacks, manual controllers
- Subscriber(s): `cmd_vel_to_ackermann` or `mode_manager` (when `mode=manual`)

## Semantics
Desired base motion command.

In an Ackermann vehicle, this is treated as a high-level command and converted to steering angle + speed.
