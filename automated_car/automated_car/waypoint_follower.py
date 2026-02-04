from __future__ import annotations

import math
from typing import Optional

import rclpy
from rclpy.node import Node
from rclpy._rclpy_pybind11 import RCLError

from ackermann_msgs.msg import AckermannDriveStamped
from nav_msgs.msg import Odometry, Path


def yaw_from_quaternion(x: float, y: float, z: float, w: float) -> float:
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


class WaypointFollower(Node):
    def __init__(self) -> None:
        super().__init__('waypoint_follower')

        self.declare_parameter('waypoints_topic', '/waypoints')
        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('output_topic', '/controller/waypoint_cmd')
        self.declare_parameter('wheelbase', 0.33)
        self.declare_parameter('lookahead_distance', 1.5)
        self.declare_parameter('target_speed', 1.0)
        self.declare_parameter('max_steering_angle', 0.6)
        self.declare_parameter('frame_id', 'base_link')

        self._wheelbase = float(self.get_parameter('wheelbase').value)
        self._lookahead = float(self.get_parameter('lookahead_distance').value)
        self._target_speed = float(self.get_parameter('target_speed').value)
        self._max_steer = float(self.get_parameter('max_steering_angle').value)
        self._frame_id = str(self.get_parameter('frame_id').value)

        waypoints_topic = str(self.get_parameter('waypoints_topic').value)
        odom_topic = str(self.get_parameter('odom_topic').value)
        output_topic = str(self.get_parameter('output_topic').value)

        self._publisher = self.create_publisher(AckermannDriveStamped, output_topic, 10)
        self._sub_path = self.create_subscription(Path, waypoints_topic, self._on_path, 10)
        self._sub_odom = self.create_subscription(Odometry, odom_topic, self._on_odom, 10)

        self._path: Optional[Path] = None
        self._latest_odom: Optional[Odometry] = None

        self._timer = self.create_timer(0.05, self._on_timer)

        self.get_logger().info(
            f'waypoint_follower started: {waypoints_topic} + {odom_topic} -> '
            f'{output_topic}'
        )

    def _clamp(self, v: float, lo: float, hi: float) -> float:
        return max(lo, min(hi, v))

    def _on_path(self, msg: Path) -> None:
        self._path = msg

    def _on_odom(self, msg: Odometry) -> None:
        self._latest_odom = msg

    def _find_lookahead_point_vehicle_frame(
        self, path: Path, odom: Odometry
    ) -> Optional[tuple[float, float]]:
        px = float(odom.pose.pose.position.x)
        py = float(odom.pose.pose.position.y)
        q = odom.pose.pose.orientation
        yaw = yaw_from_quaternion(float(q.x), float(q.y), float(q.z), float(q.w))

        cos_y = math.cos(-yaw)
        sin_y = math.sin(-yaw)

        best: Optional[tuple[float, float]] = None
        best_dist_err = float('inf')

        for pose_stamped in path.poses:
            wx = float(pose_stamped.pose.position.x)
            wy = float(pose_stamped.pose.position.y)
            dx = wx - px
            dy = wy - py

            vx = dx * cos_y - dy * sin_y
            vy = dx * sin_y + dy * cos_y

            if vx <= 0.0:
                continue

            dist = math.hypot(vx, vy)
            dist_err = abs(dist - self._lookahead)
            if dist_err < best_dist_err:
                best_dist_err = dist_err
                best = (vx, vy)

        return best

    def _compute_steering(self, target_x: float, target_y: float) -> float:
        ld = math.hypot(target_x, target_y)
        if ld < 1e-6:
            return 0.0

        curvature = 2.0 * target_y / (ld * ld)
        steer = math.atan(self._wheelbase * curvature)
        return self._clamp(steer, -self._max_steer, self._max_steer)

    def _on_timer(self) -> None:
        if self._path is None or self._latest_odom is None:
            return

        target = self._find_lookahead_point_vehicle_frame(self._path, self._latest_odom)
        if target is None:
            return

        tx, ty = target
        steer = self._compute_steering(tx, ty)

        out = AckermannDriveStamped()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = self._frame_id
        out.drive.speed = float(self._target_speed)
        out.drive.steering_angle = float(steer)

        self._publisher.publish(out)


def main(args: Optional[list[str]] = None) -> None:
    rclpy.init(args=args)
    node = WaypointFollower()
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
