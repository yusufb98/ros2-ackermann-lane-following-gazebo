# Launch: demo_lane.launch.py

## Purpose
Run a lane-following demo with LiDAR-assisted safety:
- consume `/camera/image_raw`
- produce `/controller/lane_cmd`
- switch target lane (`/lane/desired_lane`) when an obstacle is detected ahead
- slow/stop near obstacles via LiDAR override
- route commands through `mode_manager` and `safety_gate`

## Nodes
- `lane_follower` -> publishes `/controller/lane_cmd` (listens to `/lane/desired_lane`)
- `lane_obstacle_switcher` -> publishes `/lane/desired_lane`
- `lidar_avoidance` -> publishes `/controller/lidar_cmd`
- `mode_manager` (mode=`lane`) -> publishes `/ackermann_cmd_raw`
	- When `enable_lidar_override=true`, LiDAR commands temporarily override lane commands.
- `safety_gate` -> publishes `/ackermann_cmd`

## Usage
- `ros2 launch automated_car demo_lane.launch.py`

## Expected topics
- Subscribes: `/camera/image_raw`, `/scan`
- Publishes: `/controller/lane_cmd`, `/controller/lidar_cmd`, `/lane/desired_lane`,
  `/ackermann_cmd_raw`, `/ackermann_cmd`

## Debug

After building, you can run the bundled debug script:

- `bash "$(ros2 pkg prefix automated_car)/share/automated_car/scripts/debug_lane_demo.sh"`

## Notes
`lane_follower` requires `cv_bridge` and OpenCV/numpy.
