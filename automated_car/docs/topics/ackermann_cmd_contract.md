# Control contract

## Summary
The control stack is designed around a single, final vehicle interface topic:
- Final output: `/ackermann_cmd`

All control sources are routed through `mode_manager` and then gated by `safety_gate`:
- Raw (pre-safety) output: `/ackermann_cmd_raw`

## Controller topics
- `/controller/waypoint_cmd`
- `/controller/lidar_cmd`
- `/controller/lane_cmd`

## Safety
- `/e_stop` (`std_msgs/msg/Bool`) forces speed to 0
