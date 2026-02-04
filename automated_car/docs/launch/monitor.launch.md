# Launch: monitor.launch.py

## Purpose
Open a simple GUI monitor for the running system:
- RViz: visualize `/scan`, `/odom`, `/camera/image_raw`
- RViz: visualize car markers on `/automated_car/markers`
- Print `/mode_manager/status` to the launch output (optional)

This is meant to be run **after** you start a demo / simulation.

## Usage
- `ros2 launch automated_car monitor.launch.py`

Arguments:
- `use_sim_time` (default: `true`)
- `enable_status_echo` (default: `true`)

## Notes
- RViz uses `Fixed Frame = odom`.
- The launch publishes static TFs for `base_link -> lidar_link` and `base_link -> camera_link` so that sensor frames can be visualized.
- The launch also publishes `odom -> base_link` TF by converting `/odom` messages into TF (this avoids missing-TF errors in RViz).
