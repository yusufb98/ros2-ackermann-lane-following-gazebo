# Validation: Gazebo Sim 6

This is a practical checklist to validate the Gazebo integration end-to-end.

## 1) Bringup (sim + bridges)

- GUI mode:
  - `ros2 launch automated_car_gz bringup.launch.py`

- Headless server only (no rendering):
  - `ros2 launch automated_car_gz bringup.launch.py gz_args:='-r -v 4 -s' enable_sensors:=false`

- Headless server with rendering (needed for GPU LiDAR + camera):
  - `ros2 launch automated_car_gz bringup.launch.py gz_args:='-r -v 4 -s --headless-rendering' enable_sensors:=true`

Expected:
- Model spawns successfully
- `/clock` is available
- `/odom` is available (remapped from Gazebo odometry)

## 2) Quick motion test

In another terminal:
- `ros2 topic pub -1 /ackermann_cmd ackermann_msgs/msg/AckermannDriveStamped "{drive: {speed: 1.0, steering_angle: 0.2}}"`

Expected:
- Vehicle moves and turns in the sim.

## 3) Sensor topics (optional)

If `enable_sensors:=true` and rendering is enabled, validate:
- `ros2 topic echo /scan --once`
- `ros2 topic hz /scan`
- `ros2 topic echo /camera/image_raw --once`
- `ros2 topic echo /camera/camera_info --once`

Expected:
- `/scan` publishes `sensor_msgs/msg/LaserScan`
- `/camera/image_raw` publishes `sensor_msgs/msg/Image`

## 4) Full stack in sim (recommended)

Bring up Gazebo + the project control stack together:
- `ros2 launch automated_car_gz sim_control_stack.launch.py`

Drive with:
- `ros2 topic pub -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 1.0}, angular: {z: 0.2}}"`

Expected:
- `mode_manager` produces `/ackermann_cmd_raw`
- `safety_gate` produces `/ackermann_cmd`
- Vehicle moves in Gazebo

## 5) Controller demos in sim (one command)

- Waypoint follower demo:
  - `ros2 launch automated_car_gz demo_waypoint_sim.launch.py`

- LiDAR avoidance demo (requires sensors + rendering):
  - `ros2 launch automated_car_gz demo_lidar_sim.launch.py`
  - Headless + rendering: `ros2 launch automated_car_gz demo_lidar_sim.launch.py gz_args:='-r -v 4 -s --headless-rendering'`

- Lane follower demo (requires sensors + rendering):
  - `ros2 launch automated_car_gz demo_lane_sim.launch.py`
  - Headless + rendering: `ros2 launch automated_car_gz demo_lane_sim.launch.py gz_args:='-r -v 4 -s --headless-rendering'`

## Troubleshooting: stale publishers / wrong commands

If you see unexpected values on `/ackermann_cmd` (or multiple publishers), you likely have leftover demo processes still running.

Use the cleanup helper, then re-run your demo:
- From the workspace root (`ros2_ws/`): `./scripts/kill_automated_car_demo_processes.sh`

If you often stop demos with `timeout` or by closing the terminal, prefer running them through:
- `./scripts/run_with_automated_car_cleanup.sh ros2 launch automated_car_gz demo_lane_sim.launch.py ...`

