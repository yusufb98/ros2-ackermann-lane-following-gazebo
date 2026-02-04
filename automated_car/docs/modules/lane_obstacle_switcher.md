# Module: lane_obstacle_switcher

## Purpose
Monitor LiDAR data and publish lane change commands when obstacles are detected ahead.

## Inputs
- Topic: `/scan` (`sensor_msgs/msg/LaserScan`)

## Outputs
- Topic: `/lane/desired_lane` (`std_msgs/msg/String`) — publishes `"left"` or `"right"`

## Behavior

1. Extract minimum range from front sector of LiDAR scan
2. If obstacle detected within threshold distance:
   - Switch from default lane to opposite lane
   - Hold new lane for configured duration
3. After hold period expires and no obstacle:
   - Return to default lane
4. Cooldown prevents rapid oscillation

```
        [Default Lane]
              |
              v
    +------------------+
    | Obstacle Ahead?  |----No---> Stay in default lane
    +------------------+
              |
             Yes
              v
    +------------------+
    | Switch to Other  |
    | Lane             |
    +------------------+
              |
              v
    +------------------+
    | Hold for N sec   |
    +------------------+
              |
              v
    +------------------+
    | Clear + Cooldown |-----> Return to default
    | Expired?         |
    +------------------+
```

## Parameters

| Parameter | Type | Default | Description |
|-----------|------|---------|-------------|
| `scan_topic` | string | `/scan` | LiDAR topic |
| `output_topic` | string | `/lane/desired_lane` | Output lane command |
| `default_lane` | string | `right` | Default lane (`left` or `right`) |
| `front_sector_deg` | double | `30.0` | Front scan sector width (degrees) |
| `obstacle_distance` | double | `1.5` | Detection threshold (meters) |
| `min_valid_range` | double | `0.15` | Ignore readings closer than this |
| `switch_hold_sec` | double | `3.0` | Minimum time in switched lane |
| `cooldown_sec` | double | `3.0` | Minimum time between switches |
| `publish_rate_hz` | double | `5.0` | Lane command publish rate |
| `debug` | bool | `false` | Enable debug logging |

## Notes

- This node only outputs lane selection. The `lane_follower` is responsible for producing steering commands.
- The front-sector minimum range ignores NaN/inf and values outside `[range_min, range_max]` to avoid false triggers.
- Recommended settings for simulation:
  - `obstacle_distance: 2.5` — detect obstacles at safe distance
  - `switch_hold_sec: 8.0` — stay in new lane long enough to pass obstacle
  - `cooldown_sec: 10.0` — prevent oscillation
