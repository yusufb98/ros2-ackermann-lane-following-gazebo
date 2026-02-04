# Autonomous Vehicle Control Stack

[![ROS 2](https://img.shields.io/badge/ROS%202-Humble-blue?logo=ros)](https://docs.ros.org/en/humble/)
[![Gazebo](https://img.shields.io/badge/Gazebo-Sim%206-orange?logo=gazebo)](https://gazebosim.org/)
[![Python](https://img.shields.io/badge/Python-3.10+-green?logo=python)](https://python.org)
[![License](https://img.shields.io/badge/License-MIT-yellow)](automated_car/LICENSE)

A complete **Ackermann-based autonomous vehicle control architecture** with **Gazebo Sim 6** integration, featuring lane following, obstacle handling, and waypoint navigation.

Demo media (optional): place `assets/demo.gif` under [assets/](assets/) (see [assets/README.md](assets/README.md)).

---

## Features

| Feature | Description |
|---------|-------------|
| **Lane following** | Camera-based lane detection using HSV segmentation with adaptive peak detection |
| **Obstacle handling** | LiDAR-based obstacle detection with automatic lane switching |
| **Waypoint navigation** | YAML-configurable waypoint following with pure pursuit |
| **Local mapping** | Real-time `/map` `OccupancyGrid` from `/scan` + TF (odometry-local, not SLAM) |
| **Safety gate** | Speed/steering limits and emergency stop capability |
| **Mode manager** | Runtime switchable control modes (lane/lidar/waypoint/teleop) |
| **Ackermann control** | Steering geometry via `ackermann_msgs` |
| **Gazebo Sim 6** | Full simulation with sensors, physics, and ROS 2 bridge |

---

## Architecture

```mermaid
flowchart LR
  subgraph Controllers
    WP[waypoint_follower] -->|/controller/waypoint_cmd| MM[mode_manager]
    LA[lidar_avoidance] -->|/controller/lidar_cmd| MM
    LF[lane_follower] -->|/controller/lane_cmd| MM
  end

  Teleop[/cmd_vel/] --> MM

  MM -->|/ackermann_cmd_raw| SG[safety_gate]
  SG -->|/ackermann_cmd| A2T[ackermann_to_twist]
  A2T -->|/cmd_vel| GZ[(Gazebo Sim 6)]

  GZ -->|sensors| BR[ros_gz_bridge] -->|/scan, /camera/*| ROS[(ROS 2)]
```

---

## Package Structure

```
automated-car/
├── automated_car/           # Main Python package (ament_python)
│   ├── automated_car/       # Node implementations
│   │   ├── lane_follower.py           # Camera-based lane following
│   │   ├── lane_obstacle_switcher.py  # LiDAR obstacle detection
│   │   ├── lidar_avoidance.py         # Emergency LiDAR stop
│   │   ├── waypoint_follower.py       # Pure pursuit waypoint following
│   │   ├── mode_manager.py            # Control mode multiplexer
│   │   ├── safety_gate.py             # Speed/steering limiter
│   │   └── ...
│   ├── launch/              # Demo launch files
│   ├── config/              # YAML configurations
│   └── docs/                # Detailed documentation
├── automated_car_gz/        # Gazebo simulation (ament_cmake)
│   ├── models/              # SDF vehicle model with sensors
│   ├── worlds/              # Track environments
│   └── launch/              # Sim launch files
└── automated_car_description/  # URDF/Xacro (future)
```

---

## Quick Start

### Prerequisites

```bash
# Ubuntu 22.04 + ROS 2 Humble
sudo apt-get update
sudo apt-get install -y \
  ros-humble-ackermann-msgs \
  ros-humble-ros-gz-sim \
  ros-humble-ros-gz-bridge \
  ignition-gazebo6
```

### Build

```bash
cd ~/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select \
  automated_car automated_car_gz automated_car_description
source install/setup.bash
```

### Run the lane-following demo

```bash
# Terminal 1: Launch simulation with lane following
ros2 launch automated_car_gz demo_lane_sim.launch.py

# Terminal 2: Monitor vehicle behavior
ros2 topic echo /lane/desired_lane    # Current lane
ros2 topic echo /ackermann_cmd        # Control output
```

Debug script (optional):

```bash
# After building, run the bundled sanity checks
bash "$(ros2 pkg prefix automated_car)/share/automated_car/scripts/debug_lane_demo.sh"

# When approaching an obstacle, expect:
# - /lane/desired_lane changes
# - /mode_manager/status shows effective=lidar_override
```

### Optional: RViz monitor + `/map` (OccupancyGrid)

Launch RViz with the project config and enable the mapper node (publishes `/map`).

```bash
# Terminal 2 (or 3): RViz + monitoring + optional mapper
ros2 launch automated_car monitor.launch.py enable_mapper:=true
```

Verification:

```bash
ros2 topic echo /map --once
ros2 topic hz /map
```

---

## Available Demos

### 1) Lane following (camera + LiDAR)

```bash
ros2 launch automated_car_gz demo_lane_sim.launch.py
```

The vehicle follows lane markings and automatically switches lanes when obstacles are detected.

### 2) LiDAR avoidance

```bash
ros2 launch automated_car_gz demo_lidar_sim.launch.py
```

Pure LiDAR-based obstacle avoidance with speed reduction.

### 3) Waypoint navigation

```bash
ros2 launch automated_car_gz demo_waypoint_sim.launch.py
```

Follows predefined waypoints from `config/waypoints_demo.yaml`.

---

## Key Topics

| Topic | Type | Description |
|-------|------|-------------|
| `/ackermann_cmd` | `AckermannDriveStamped` | Final control command (post-safety) |
| `/ackermann_cmd_raw` | `AckermannDriveStamped` | Pre-safety control command |
| `/controller/lane_cmd` | `AckermannDriveStamped` | Lane follower output |
| `/lane/desired_lane` | `String` | Current target lane (`left`/`right`) |
| `/scan` | `LaserScan` | 2D LiDAR data |
| `/camera/image_raw` | `Image` | Front camera feed |
| `/map` | `OccupancyGrid` | Local occupancy grid built from LiDAR rays |

---

## Configuration

### Lane follower parameters

```yaml
lane_follower:
  target_speed: 0.4          # m/s
  kp_steering: 0.8           # Proportional gain
  white_v_min: 150           # HSV V threshold for lane detection
  roi_y_start: 0.45          # Region of interest (bottom 55%)
```

### Obstacle switcher parameters

```yaml
lane_obstacle_switcher:
  obstacle_distance: 2.5     # Detection range (m)
  front_sector_deg: 25.0     # LiDAR scan sector
  switch_hold_sec: 8.0       # Minimum time in switched lane
  cooldown_sec: 10.0         # Minimum time between switches
```

---

## Documentation

Detailed documentation is available in `automated_car/docs/`:

- [Module Overview](automated_car/docs/modules/overview.md)
- [Lane Follower](automated_car/docs/modules/lane_follower.md)
- [Occupancy Grid Mapper](automated_car/docs/modules/occupancy_grid_mapper.md)
- [Gazebo Validation](automated_car/docs/validation/gazebo_sim.md)
- [Topic Reference](automated_car/docs/topics/)

---

## Testing

```bash
# Run all tests
colcon test --packages-select automated_car

# Check results
colcon test-result --verbose
```

---

## Contributing

Contributions are welcome! Please read [CONTRIBUTING.md](CONTRIBUTING.md) for guidelines.

---

## License

This project is licensed under the MIT License - see the [LICENSE](automated_car/LICENSE) file for details.

---

## Author

**Yusuf BAYKAN** - Autonomous Vehicle Control Stack for ROS 2

---

<p align="center">
  <i>Built with ROS 2 Humble and Gazebo Sim 6</i>
</p>
