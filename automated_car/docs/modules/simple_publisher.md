# Module: simple_publisher

## Purpose
Publishes a simple string message periodically for smoke-testing the workspace and demonstrating ROS 2 node structure.

## Responsibilities
- Publish `std_msgs/msg/String` on `automated_car/chatter`.

## Inputs
- None

## Outputs
- Topic: `/automated_car/chatter` (`std_msgs/msg/String`)

## Parameters
- None

## Notes
This node is intentionally minimal and is not part of the autonomous stack.
