from __future__ import annotations

import math
import time
from typing import Optional

import rclpy
from rclpy.node import Node
from rclpy._rclpy_pybind11 import RCLError
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import LaserScan
from std_msgs.msg import String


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


class LaneObstacleSwitcher(Node):
    def __init__(self) -> None:
        super().__init__('lane_obstacle_switcher')

        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('output_topic', '/lane/desired_lane')
        self.declare_parameter('default_lane', 'right')  # 'left' or 'right'
        self.declare_parameter('front_sector_deg', 30.0)
        # Optional separate sector for clearing (switching back to default lane).
        # Set <= 0 to reuse front_sector_deg.
        self.declare_parameter('clear_front_sector_deg', -1.0)
        self.declare_parameter('obstacle_distance', 1.5)
        self.declare_parameter('min_valid_range', 0.15)
        self.declare_parameter('switch_hold_sec', 3.0)
        self.declare_parameter('cooldown_sec', 3.0)
        # When we are in the non-default lane, require the scan to be valid and
        # obstacle-free for some time before switching back. This avoids flicker
        # caused by occasional invalid /scan readings (front_range=None).
        self.declare_parameter('require_valid_range_to_clear', True)
        self.declare_parameter('clear_confirm_sec', 0.8)
        self.declare_parameter('clear_hysteresis_m', 0.2)
        self.declare_parameter('publish_rate_hz', 5.0)
        self.declare_parameter('debug', False)

        scan_topic = str(self.get_parameter('scan_topic').value)
        output_topic = str(self.get_parameter('output_topic').value)

        self._default_lane = (
            str(self.get_parameter('default_lane').value).strip().lower() or 'right'
        )
        if self._default_lane not in ('left', 'right'):
            self._default_lane = 'right'

        self._front_deg = float(self.get_parameter('front_sector_deg').value)
        self._clear_front_deg = float(self.get_parameter('clear_front_sector_deg').value)
        if self._clear_front_deg <= 0.0:
            self._clear_front_deg = self._front_deg
        self._obst_dist = float(self.get_parameter('obstacle_distance').value)
        self._min_valid = float(self.get_parameter('min_valid_range').value)
        self._hold_sec = float(self.get_parameter('switch_hold_sec').value)
        self._cooldown_sec = float(self.get_parameter('cooldown_sec').value)
        self._require_valid_to_clear = _coerce_bool(
            self.get_parameter('require_valid_range_to_clear').value
        )
        self._clear_confirm_sec = float(self.get_parameter('clear_confirm_sec').value)
        self._clear_hyst = float(self.get_parameter('clear_hysteresis_m').value)
        self._publish_rate = float(self.get_parameter('publish_rate_hz').value)
        self._debug = _coerce_bool(self.get_parameter('debug').value)
        self._last_debug_t = 0.0

        self._desired_lane = self._default_lane
        self._hold_until = 0.0
        self._cooldown_until = 0.0
        self._clear_since: Optional[float] = None

        self._min_front_range: Optional[float] = None
        self._min_clear_range: Optional[float] = None
        self._last_scan_time = 0.0

        self._pub = self.create_publisher(String, output_topic, 10)
        self._sub = self.create_subscription(
            LaserScan, scan_topic, self._on_scan, qos_profile_sensor_data
        )

        period = 1.0 / max(1e-3, self._publish_rate)
        self._timer = self.create_timer(period, self._on_timer)

        self.get_logger().info(
            f'lane_obstacle_switcher started: {scan_topic} -> {output_topic} '
            f'(default_lane={self._default_lane})'
        )

    def _other_lane(self, lane: str) -> str:
        return 'left' if lane == 'right' else 'right'

    def _front_sector_min(self, msg: LaserScan, sector_deg: float) -> Optional[float]:
        n = len(msg.ranges)
        if n == 0:
            return None

        inc = float(msg.angle_increment)
        if abs(inc) <= 1e-12:
            return None

        if sector_deg <= 0.0:
            return None

        front_half = 0.5 * math.radians(float(sector_deg))
        a = float(msg.angle_min)

        best: Optional[float] = None
        min_range = float(msg.range_min) if float(msg.range_min) > 0.0 else 0.0
        max_range = float(msg.range_max) if float(msg.range_max) > 0.0 else 0.0
        min_valid = max(float(self._min_valid), min_range)

        # Iterate instead of indexing math so we handle negative increments and
        # odd scan configurations reliably.
        for r in msg.ranges:
            if -front_half <= a <= front_half:
                if math.isfinite(r):
                    rr = float(r)
                    # Many simulators/sensors report very-close obstacles as
                    # values below range_min (sometimes even 0.0). Treat those
                    # as "at minimum range" instead of discarding them; otherwise
                    # we can flip to None right when we're closest to the obstacle.
                    if rr <= 0.0 or rr < min_valid:
                        rr = float(min_valid)

                    if (max_range <= 0.0 or rr <= max_range):
                        if best is None or rr < best:
                            best = rr
            a += inc

        return best

    def _on_scan(self, msg: LaserScan) -> None:
        self._min_front_range = self._front_sector_min(msg, self._front_deg)
        self._min_clear_range = self._front_sector_min(msg, self._clear_front_deg)
        self._last_scan_time = time.monotonic()

    def _on_timer(self) -> None:
        now = time.monotonic()

        valid_front = self._min_front_range is not None
        valid_clear = self._min_clear_range is not None

        obstacle_switch = False
        if valid_front:
            obstacle_switch = float(self._min_front_range) <= float(self._obst_dist)

        obstacle_clear = False
        if valid_clear:
            obstacle_clear = float(self._min_clear_range) <= float(self._obst_dist)

        # If we're in the default lane and see an obstacle ahead, switch.
        if self._desired_lane == self._default_lane:
            if obstacle_switch and now >= self._cooldown_until:
                self._desired_lane = self._other_lane(self._desired_lane)
                self._hold_until = now + max(0.0, self._hold_sec)
                self._cooldown_until = now + max(0.0, self._cooldown_sec)
                self._clear_since = None
        else:
            # We are in the other lane: keep it at least for hold duration.
            # Use the (optionally) narrower clear sector to decide if we're still blocked.
            if obstacle_clear:
                self._clear_since = None
            else:
                # If scan is invalid, treat as unknown (not "clear").
                if (not valid_clear) and self._require_valid_to_clear:
                    self._clear_since = None
                else:
                    # Apply hysteresis when clearing so we don't switch back too early.
                    # If range is valid, require it to be comfortably beyond the obstacle distance.
                    if valid_clear:
                        clear_threshold = float(self._obst_dist) + max(
                            0.0, float(self._clear_hyst)
                        )
                        if float(self._min_clear_range) <= clear_threshold:
                            self._clear_since = None
                        else:
                            if self._clear_since is None:
                                self._clear_since = now
                    else:
                        # valid_front==False but we're allowed to clear without it
                        if self._clear_since is None:
                            self._clear_since = now

                    if (
                        now >= self._hold_until
                        and self._clear_since is not None
                        and (now - self._clear_since) >= max(0.0, float(self._clear_confirm_sec))
                    ):
                        self._desired_lane = self._default_lane
                        self._clear_since = None

        out = String()
        out.data = self._desired_lane
        self._pub.publish(out)

        # Debug logging
        if self._debug:
            now_mono = time.monotonic()
            if now_mono - self._last_debug_t >= 0.5:
                self._last_debug_t = now_mono
                rng_str = (
                    f'{self._min_front_range:.2f}'
                    if self._min_front_range is not None
                    else 'None'
                )
                clear_str = (
                    f'{self._min_clear_range:.2f}'
                    if self._min_clear_range is not None
                    else 'None'
                )
                self.get_logger().info(
                    f'front_range={rng_str} clear_range={clear_str} obst_dist={self._obst_dist:.1f} '
                    f'obst_switch={obstacle_switch} obst_clear={obstacle_clear} lane={self._desired_lane}'
                )


def main(args: Optional[list[str]] = None) -> None:
    rclpy.init(args=args)
    node = LaneObstacleSwitcher()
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
