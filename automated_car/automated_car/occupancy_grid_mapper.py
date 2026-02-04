from __future__ import annotations

import math
import time
from dataclasses import dataclass
from typing import Optional

import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import QoSProfile
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener


def _quat_to_yaw(x: float, y: float, z: float, w: float) -> float:
    # yaw (Z) from quaternion
    # https://en.wikipedia.org/wiki/Conversion_between_quaternions_and_Euler_angles
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


def _logit(p: float) -> float:
    p = min(max(p, 1e-6), 1.0 - 1e-6)
    return math.log(p / (1.0 - p))


def _bresenham(x0: int, y0: int, x1: int, y1: int):
    dx = abs(x1 - x0)
    sx = 1 if x0 < x1 else -1
    dy = -abs(y1 - y0)
    sy = 1 if y0 < y1 else -1
    err = dx + dy

    x, y = x0, y0
    while True:
        yield x, y
        if x == x1 and y == y1:
            break
        e2 = 2 * err
        if e2 >= dy:
            err += dy
            x += sx
        if e2 <= dx:
            err += dx
            y += sy


@dataclass(frozen=True)
class MapSpec:
    frame_id: str
    resolution: float
    width: int
    height: int
    origin_x: float
    origin_y: float


class OccupancyGridMapper(Node):
    """
    Build a simple 2D occupancy grid from LaserScan + TF.

    This is intentionally lightweight (no SLAM): it assumes odometry/TF is good
    enough and updates cells in a rolling fixed-size grid.
    """

    def __init__(self) -> None:
        super().__init__('occupancy_grid_mapper')

        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('map_topic', '/map')
        self.declare_parameter('map_frame', 'odom')
        self.declare_parameter('max_range', 8.0)

        self.declare_parameter('resolution', 0.2)
        self.declare_parameter('width', 200)
        self.declare_parameter('height', 200)
        self.declare_parameter('origin_x', -20.0)
        self.declare_parameter('origin_y', -20.0)

        # Probability model
        self.declare_parameter('p_occ', 0.70)
        self.declare_parameter('p_free', 0.35)
        self.declare_parameter('logodds_min', -5.0)
        self.declare_parameter('logodds_max', 5.0)

        # Publishing
        self.declare_parameter('publish_rate_hz', 5.0)
        self.declare_parameter('publish_unknown_as', -1)  # -1 unknown or 50 as neutral

        scan_topic = str(self.get_parameter('scan_topic').value)
        map_topic = str(self.get_parameter('map_topic').value)

        map_frame = str(self.get_parameter('map_frame').value)
        resolution = float(self.get_parameter('resolution').value)
        width = int(self.get_parameter('width').value)
        height = int(self.get_parameter('height').value)
        origin_x = float(self.get_parameter('origin_x').value)
        origin_y = float(self.get_parameter('origin_y').value)

        self._spec = MapSpec(
            frame_id=map_frame,
            resolution=resolution,
            width=width,
            height=height,
            origin_x=origin_x,
            origin_y=origin_y,
        )

        self._max_range = float(self.get_parameter('max_range').value)

        self._l_occ = _logit(float(self.get_parameter('p_occ').value))
        self._l_free = _logit(float(self.get_parameter('p_free').value))
        self._l_min = float(self.get_parameter('logodds_min').value)
        self._l_max = float(self.get_parameter('logodds_max').value)

        self._unknown_val = int(self.get_parameter('publish_unknown_as').value)

        self._logodds = np.zeros((self._spec.height, self._spec.width), dtype=np.float32)
        self._touched = np.zeros((self._spec.height, self._spec.width), dtype=np.bool_)
        self._dirty = False

        self._tf_buffer = Buffer(cache_time=rclpy.duration.Duration(seconds=10.0))
        self._tf_listener = TransformListener(self._tf_buffer, self)

        qos = QoSProfile(depth=5)
        self._scan_sub = self.create_subscription(LaserScan, scan_topic, self._on_scan, qos)
        self._map_pub = self.create_publisher(OccupancyGrid, map_topic, qos)

        publish_rate = float(self.get_parameter('publish_rate_hz').value)
        publish_rate = max(publish_rate, 0.1)
        self._publish_timer = self.create_timer(1.0 / publish_rate, self._publish_if_dirty)

        self.get_logger().info(
            "occupancy_grid_mapper started: "
            f"scan={scan_topic} -> map={map_topic} "
            f"(frame={self._spec.frame_id}, "
            f"{self._spec.width}x{self._spec.height}@{self._spec.resolution}m)"
        )

        self._last_warn_time = 0.0

    def _world_to_grid(self, x: float, y: float) -> Optional[tuple[int, int]]:
        gx = int(math.floor((x - self._spec.origin_x) / self._spec.resolution))
        gy = int(math.floor((y - self._spec.origin_y) / self._spec.resolution))
        if gx < 0 or gy < 0 or gx >= self._spec.width or gy >= self._spec.height:
            return None
        return gx, gy

    def _integrate_ray(self, x0: float, y0: float, x1: float, y1: float, hit: bool) -> None:
        start = self._world_to_grid(x0, y0)
        end = self._world_to_grid(x1, y1)
        if start is None or end is None:
            return

        x0i, y0i = start
        x1i, y1i = end

        cells = list(_bresenham(x0i, y0i, x1i, y1i))
        if not cells:
            return

        # Free along the path, occupied at end if hit.
        for cx, cy in cells[:-1]:
            updated = self._logodds[cy, cx] + self._l_free
            self._logodds[cy, cx] = float(np.clip(updated, self._l_min, self._l_max))
            self._touched[cy, cx] = True

        if hit:
            cx, cy = cells[-1]
            updated = self._logodds[cy, cx] + self._l_occ
            self._logodds[cy, cx] = float(np.clip(updated, self._l_min, self._l_max))
            self._touched[cy, cx] = True

    def _lookup_2d_transform(
        self, target_frame: str, source_frame: str, stamp
    ) -> Optional[TransformStamped]:
        try:
            return self._tf_buffer.lookup_transform(target_frame, source_frame, stamp)
        except Exception as exc:  # tf2_ros throws multiple exception types
            now = time.monotonic()
            if now - self._last_warn_time > 2.0:
                self._last_warn_time = now
                self.get_logger().warn(
                    f"TF lookup failed ({source_frame} -> {target_frame}): {exc}"
                )
            return None

    def _on_scan(self, msg: LaserScan) -> None:
        tf = self._lookup_2d_transform(self._spec.frame_id, msg.header.frame_id, msg.header.stamp)
        if tf is None:
            return

        tx = float(tf.transform.translation.x)
        ty = float(tf.transform.translation.y)
        q = tf.transform.rotation
        yaw = _quat_to_yaw(float(q.x), float(q.y), float(q.z), float(q.w))

        cos_y = math.cos(yaw)
        sin_y = math.sin(yaw)

        angle = float(msg.angle_min)
        max_range = min(float(msg.range_max), self._max_range)

        # Ray origin in map frame is the lidar position.
        x0, y0 = tx, ty

        for r in msg.ranges:
            # Validity
            if math.isfinite(r):
                r_val = float(r)
            else:
                r_val = max_range

            hit = r_val < max_range
            r_use = min(r_val, max_range)

            # End point in scan frame.
            px = r_use * math.cos(angle)
            py = r_use * math.sin(angle)

            # Transform point into map frame.
            x1 = tx + cos_y * px - sin_y * py
            y1 = ty + sin_y * px + cos_y * py

            self._integrate_ray(x0, y0, x1, y1, hit=hit)
            angle += float(msg.angle_increment)

        self._dirty = True

    def _publish_if_dirty(self) -> None:
        if not self._dirty:
            return

        msg = OccupancyGrid()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self._spec.frame_id

        msg.info.resolution = float(self._spec.resolution)
        msg.info.width = int(self._spec.width)
        msg.info.height = int(self._spec.height)
        msg.info.origin.position.x = float(self._spec.origin_x)
        msg.info.origin.position.y = float(self._spec.origin_y)
        msg.info.origin.position.z = 0.0
        msg.info.origin.orientation.w = 1.0

        # Convert log-odds to occupancy values.
        out = np.full((self._spec.height, self._spec.width), self._unknown_val, dtype=np.int8)

        touched = self._touched
        if np.any(touched):
            logodds = self._logodds
            p = 1.0 / (1.0 + np.exp(-logodds))
            occ = (p * 100.0).astype(np.int16)
            occ = np.clip(occ, 0, 100).astype(np.int8)
            out[touched] = occ[touched]

        msg.data = out.flatten(order='C').tolist()
        self._map_pub.publish(msg)

        self._dirty = False


def main(args=None) -> None:
    rclpy.init(args=args)
    node = OccupancyGridMapper()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    main()
