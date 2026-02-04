# Launch: demo_lidar.launch.py

## Purpose
Run a minimal LiDAR avoidance demo:
- consume `/scan`
- produce `/controller/lidar_cmd`
- route commands through `mode_manager` and `safety_gate`

## Nodes
- `lidar_avoidance` -> publishes `/controller/lidar_cmd`
- `mode_manager` (mode=`lidar`) -> publishes `/ackermann_cmd_raw`
- `safety_gate` -> publishes `/ackermann_cmd`

Notes:
- For the Gazebo demo model, the launch sets a narrower `front_sector_deg` and a slightly higher `min_valid_range` to reduce LiDAR self-hits and keep the vehicle moving in an empty world.

## Usage
- `ros2 launch automated_car demo_lidar.launch.py`

## Expected topics
- Subscribes: `/scan`
- Publishes: `/controller/lidar_cmd`, `/ackermann_cmd_raw`, `/ackermann_cmd`
