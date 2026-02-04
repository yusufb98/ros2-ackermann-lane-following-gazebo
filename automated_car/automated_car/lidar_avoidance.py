from __future__ import annotations

import math
from typing import Optional

import rclpy
from rclpy.node import Node
from rclpy._rclpy_pybind11 import RCLError
from rclpy.qos import qos_profile_sensor_data

from ackermann_msgs.msg import AckermannDriveStamped
from sensor_msgs.msg import LaserScan


def _coerce_bool(value) -> bool:
    if isinstance(value, bool):
        return value
    if isinstance(value, (int, float)):
        return bool(value)
    if isinstance(value, str):
        v = value.strip().lower()
        if v in ('1', 'true', 't', 'yes', 'y', 'on'):
            return True
        if v in ('0', 'false', 'f', 'no', 'n', 'off', ''):
            return False
    return bool(value)


class LidarAvoidance(Node):
    def __init__(self) -> None:
        super().__init__('lidar_avoidance')

        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('output_topic', '/controller/lidar_cmd')
        # Use a wider cone for slowing down, but a narrower cone for full stop.
        # This avoids stopping when the obstacle is already off to the side during an overtake.
        self.declare_parameter('front_sector_deg', 60.0)
        self.declare_parameter('stop_sector_deg', 25.0)
        self.declare_parameter('stop_distance', 0.6)
        # Only do a full stop when extremely close.
        self.declare_parameter('hard_stop_distance', 0.45)
        self.declare_parameter('slow_distance', 1.2)
        self.declare_parameter('slow_speed_scale', 0.45)
        # Speed scale when inside stop_distance but outside hard_stop_distance.
        self.declare_parameter('stop_speed_scale', 0.18)
        self.declare_parameter('min_valid_range', 0.25)
        self.declare_parameter('max_steering_angle', 0.6)
        self.declare_parameter('max_speed', 2.0)
        self.declare_parameter('frame_id', 'base_link')
        # If false (default), only publish when an obstacle is close enough to
        # require slowing/stopping. This prevents ModeManager override from being
        # active all the time.
        self.declare_parameter('publish_when_clear', False)

        self._front_deg = float(self.get_parameter('front_sector_deg').value)
        self._stop_front_deg = float(self.get_parameter('stop_sector_deg').value)
        self._stop_dist = float(self.get_parameter('stop_distance').value)
        self._hard_stop_dist = float(self.get_parameter('hard_stop_distance').value)
        self._slow_dist = float(self.get_parameter('slow_distance').value)
        self._slow_speed_scale = float(self.get_parameter('slow_speed_scale').value)
        self._stop_speed_scale = float(self.get_parameter('stop_speed_scale').value)
        self._min_valid_range = float(self.get_parameter('min_valid_range').value)
        self._max_steer = float(self.get_parameter('max_steering_angle').value)
        self._max_speed = float(self.get_parameter('max_speed').value)
        self._frame_id = str(self.get_parameter('frame_id').value)
        self._publish_when_clear = _coerce_bool(
            self.get_parameter('publish_when_clear').value
        )

        scan_topic = str(self.get_parameter('scan_topic').value)
        output_topic = str(self.get_parameter('output_topic').value)

        self._publisher = self.create_publisher(AckermannDriveStamped, output_topic, 10)
        self._subscription = self.create_subscription(
            LaserScan, scan_topic, self._on_scan, qos_profile_sensor_data
        )

        self.get_logger().info(f'lidar_avoidance started: {scan_topic} -> {output_topic}')

    def _clamp(self, v: float, lo: float, hi: float) -> float:
        return max(lo, min(hi, v))

    def _on_scan(self, msg: LaserScan) -> None:
        slow_half = math.radians(self._front_deg) * 0.5
        stop_half = math.radians(self._stop_front_deg) * 0.5
        stop_half = min(stop_half, slow_half)

        slow_left_min = float('inf')
        slow_right_min = float('inf')
        stop_left_min = float('inf')
        stop_right_min = float('inf')

        angle = float(msg.angle_min)
        for r in msg.ranges:
            if not math.isfinite(r):
                angle += float(msg.angle_increment)
                continue

            rr = float(r)
            # If we get a finite reading below range_min (or even 0.0), treat it
            # as "at minimum range" instead of dropping it. Dropping can cause
            # the cap to disappear right when we're closest.
            min_r = float(msg.range_min) if float(msg.range_min) > 0.0 else 0.0
            if self._min_valid_range > 0.0:
                min_r = max(min_r, float(self._min_valid_range))
            if rr <= 0.0 or rr < min_r:
                rr = float(min_r)

            # Slow-down cone (wide)
            if -slow_half <= angle <= 0.0:
                slow_right_min = min(slow_right_min, rr)
            elif 0.0 < angle <= slow_half:
                slow_left_min = min(slow_left_min, rr)

            # Stop cone (narrow)
            if -stop_half <= angle <= 0.0:
                stop_right_min = min(stop_right_min, rr)
            elif 0.0 < angle <= stop_half:
                stop_left_min = min(stop_left_min, rr)

            angle += float(msg.angle_increment)

        slow_front_min = min(slow_left_min, slow_right_min)
        stop_front_min = min(stop_left_min, stop_right_min)

        # If clear, optionally publish nothing so downstream can continue using
        # lane/waypoint control without being overridden.
        if (not self._publish_when_clear) and (
            (not math.isfinite(slow_front_min)) or (slow_front_min > self._slow_dist)
        ):
            return

        hard = max(0.0, float(self._hard_stop_dist))
        stop = max(hard, float(self._stop_dist))

        if math.isfinite(stop_front_min) and stop_front_min <= hard:
            speed = 0.0
        elif math.isfinite(stop_front_min) and stop_front_min <= stop:
            scale = self._clamp(float(self._stop_speed_scale), 0.05, 1.0)
            speed = self._max_speed * scale
        elif math.isfinite(slow_front_min) and slow_front_min <= self._slow_dist:
            scale = self._clamp(float(self._slow_speed_scale), 0.05, 1.0)
            speed = self._max_speed * scale
        else:
            speed = self._max_speed

        if not math.isfinite(slow_left_min) and not math.isfinite(slow_right_min):
            steer = 0.0
        else:
            if slow_left_min < slow_right_min:
                steer = -self._max_steer
            elif slow_right_min < slow_left_min:
                steer = self._max_steer
            else:
                steer = 0.0

        steer = self._clamp(steer, -self._max_steer, self._max_steer)

        out = AckermannDriveStamped()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = self._frame_id
        out.drive.speed = float(speed)
        out.drive.steering_angle = float(steer)

        self._publisher.publish(out)


def main(args: Optional[list[str]] = None) -> None:
    rclpy.init(args=args)
    node = LidarAvoidance()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        try:
            rclpy.shutdown()
        except RCLError:
            pass
