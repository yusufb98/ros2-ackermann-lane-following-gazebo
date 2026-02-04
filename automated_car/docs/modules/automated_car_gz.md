# Package: automated_car_gz

## Purpose
Ignition Gazebo 6 (Gazebo Sim) integration: start a sim world, spawn the vehicle, and bridge control/odom topics.

## Contents
- `worlds/empty.sdf`: minimal world scaffold
- `models/automated_car/model.sdf`: minimal Ackermann vehicle model (links/joints + Ackermann steering system)
- `launch/sim.launch.py`: starts Gazebo and spawns the SDF model
- `launch/bringup.launch.py`: sim + bridges (ROS <-> Gazebo) + Ackermann-to-Twist conversion

## Current behavior
- Starts Gazebo by executing `ign gazebo` (Ignition Gazebo 6)
- Spawns `models/automated_car/model.sdf`
- Brings up `ros_gz_bridge/parameter_bridge` for:
	- `/clock`
	- `/model/automated_car/cmd_vel` (Twist command)
	- `/model/automated_car/odometry` (Odometry output)
- Runs `automated_car/ackermann_to_twist` to map the project interface topic `/ackermann_cmd` into `/model/automated_car/cmd_vel`

## Notes
- The model is intentionally simple (MVP). Sensors are not included yet.
- If you change the spawned entity name, you must also update the bridge topic paths.
