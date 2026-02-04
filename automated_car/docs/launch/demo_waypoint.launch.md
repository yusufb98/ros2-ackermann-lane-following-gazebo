# Launch: demo_waypoint.launch.py

## Purpose
Run a minimal waypoint-following demo:
- publish a waypoint path
- compute Ackermann commands from odometry
- route commands through `mode_manager` and `safety_gate`

## Nodes
- `waypoint_loader` -> publishes `/waypoints`
- `waypoint_follower` -> publishes `/controller/waypoint_cmd`
- `mode_manager` (mode=`waypoint`) -> publishes `/ackermann_cmd_raw`
- `safety_gate` -> publishes `/ackermann_cmd`

## Usage
- `ros2 launch automated_car demo_waypoint.launch.py`

## Parameters
- `yaml_path`: waypoint YAML file (defaults to the installed `config/waypoints_demo.yaml`)

## Expected topics
- Subscribes: `/odom`
- Publishes: `/waypoints`, `/controller/waypoint_cmd`, `/ackermann_cmd_raw`, `/ackermann_cmd`
