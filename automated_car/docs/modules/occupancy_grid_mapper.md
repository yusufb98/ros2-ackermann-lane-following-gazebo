# Module: occupancy_grid_mapper

Build a simple 2D occupancy grid map from LiDAR data.

This module listens to a `sensor_msgs/msg/LaserScan` (typically `/scan`) and uses TF to project rays into a fixed-size grid in the `odom` frame, then publishes a `nav_msgs/msg/OccupancyGrid` on `/map`.

It is **not SLAM**: it assumes your odometry/TF is stable enough for local mapping and visualization.

## Topics

- Subscribes: `/scan` (`sensor_msgs/msg/LaserScan`)
- Publishes: `/map` (`nav_msgs/msg/OccupancyGrid`)
- TF required: transform from the scan frame (e.g. `lidar_link`) to the map frame (default: `odom`)

## Parameters

Default config: `config/occupancy_grid_mapper.yaml`.

- `scan_topic` (string, default: `/scan`)
- `map_topic` (string, default: `/map`)
- `map_frame` (string, default: `odom`)
- `resolution` (double, default: `0.2`)
- `width` (int, default: `200`)
- `height` (int, default: `200`)
- `origin_x` (double, default: `-20.0`)
- `origin_y` (double, default: `-20.0`)
- `max_range` (double, default: `8.0`)
- `publish_rate_hz` (double, default: `5.0`)

## Usage

- Start monitor + mapper:
  - `ros2 launch automated_car monitor.launch.py enable_mapper:=true`

Then add an RViz **Map** display (or use the updated default RViz config) to view `/map`.
