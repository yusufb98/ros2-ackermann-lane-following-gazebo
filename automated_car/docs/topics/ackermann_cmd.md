# Topic: /ackermann_cmd

- Type: `ackermann_msgs/msg/AckermannDriveStamped`
- Publisher(s): `safety_gate` (output)
- Subscriber(s): vehicle interface (Gazebo plugin / ros2_control adapter)

## Semantics
Final Ackermann command for the vehicle after safety checks.
- `drive.speed`: target longitudinal speed (m/s)
- `drive.steering_angle`: target steering angle (radians)

Related topics:
- `/ackermann_cmd_raw`: pre-safety command (from `mode_manager`)
