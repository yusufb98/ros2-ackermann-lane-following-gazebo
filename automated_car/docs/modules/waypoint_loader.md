# Module: waypoint_loader

## Purpose
Load a waypoint list from a YAML file and publish it as a `nav_msgs/msg/Path`.

## Inputs
None

## Outputs
- Topic: `/waypoints` (`nav_msgs/msg/Path`)

## Parameters
- `yaml_path` (string, required)
- `output_topic` (string, default: `/waypoints`)
- `frame_id` (string, default: `map`)

## YAML format
```yaml
frame_id: map
points:
  - [0.0, 0.0]
  - [2.0, 0.0]
  - [2.0, 2.0]
```
