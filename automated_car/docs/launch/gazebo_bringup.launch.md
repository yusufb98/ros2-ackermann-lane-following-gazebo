# Launch: automated_car_gz bringup.launch.py

Bring up Gazebo Sim 6, spawn the vehicle model, and connect the control/odometry bridge.

## What it starts
- Gazebo Sim 6 (Ignition Gazebo) and spawns `automated_car_gz/models/automated_car/model.sdf`
- `ros_gz_bridge/parameter_bridge`:
  - `/clock` (Gazebo -> ROS)
  - `/model/automated_car/odometry` (Gazebo -> ROS, remapped to `/odom`)
  - `/model/automated_car/cmd_vel` (ROS -> Gazebo)
- `automated_car/ackermann_to_twist`: `/ackermann_cmd` -> `/model/automated_car/cmd_vel`

## Sensors
If `enable_sensors:=true`, bridges are created for:
- `/model/automated_car/scan` -> `/scan`
- `/model/automated_car/camera/image` -> `/camera/image_raw`
- `/model/automated_car/camera/camera_info` -> `/camera/camera_info`

Notes:
- The model uses a `gpu_lidar` sensor, which requires rendering.
- Use GUI mode, or run server-only with `--headless-rendering` if you want `/scan` and camera topics.
- The default world is `track_2lane.sdf` (under `automated_car_gz/worlds`). You can override it with `world:=...`.
- If you restart launches while an older Gazebo instance is still running, you can end up with multiple Gazebo servers / bridges publishing the same topics (e.g., multiple `/scan` and `/camera/image_raw` publishers) which looks like a “ghost vehicle” and can also break control.
  - Fix: fully stop old launches / close Gazebo, or kill them: `pkill -f "ign gazebo"; pkill -f "/ros_gz_bridge/parameter_bridge"`.
  - The sim spawn uses `ros_gz_sim create -allow_renaming false` to avoid silently spawning extra vehicles with different names.

## Usage
- GUI mode (default):
  - `ros2 launch automated_car_gz bringup.launch.py`

- Use the full lane demo (spawns + lane follower + obstacle switcher + mode manager):
  - `ros2 launch automated_car_gz demo_lane_sim.launch.py`

- Headless server-only:
  - `ros2 launch automated_car_gz bringup.launch.py gz_args:='-r -v 4 -s'`

- Headless + rendering (for sensors):
  - `ros2 launch automated_car_gz bringup.launch.py gz_args:='-r -v 4 -s --headless-rendering' enable_sensors:=true`

## Tuning
- `wheelbase_m`: wheelbase used by `ackermann_to_twist` (default: `0.30`)
- `max_yaw_rate_rad_s`: yaw-rate clamp used by `ackermann_to_twist` (default: `3.0`)

## Drive the vehicle (quick test)
- Publish an Ackermann command to `/ackermann_cmd`.
- Or run your existing control stack and make sure it produces `/ackermann_cmd` (via `safety_gate`).
