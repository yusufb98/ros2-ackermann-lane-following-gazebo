from __future__ import annotations

from dataclasses import dataclass
import math
import time
from typing import Optional

import rclpy
from rclpy.node import Node
from rclpy._rclpy_pybind11 import RCLError
from rcl_interfaces.msg import SetParametersResult

from ackermann_msgs.msg import AckermannDriveStamped
from geometry_msgs.msg import Twist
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


@dataclass(frozen=True)
class Topics:
    cmd_vel: str
    ackermann_in: str
    waypoint_cmd: str
    lidar_cmd: str
    lane_cmd: str
    ackermann_out: str


class ModeManager(Node):
    """
    A minimal command multiplexer for an Ackermann vehicle.

    Today it supports two sources:
    - manual: `/cmd_vel` (Twist) converted internally to Ackermann
    - ackermann: `/ackermann_cmd_in` forwarded to output

    Later we will add waypoint/lidar/lane controllers publishing Ackermann commands.
    """

    def __init__(self) -> None:
        super().__init__('mode_manager')

        self.declare_parameter('mode', 'manual')
        self.declare_parameter('wheelbase', 0.33)
        self.declare_parameter('max_steering_angle', 0.6)
        self.declare_parameter('max_speed', 3.0)
        self.declare_parameter('frame_id', 'base_link')
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('ackermann_in_topic', '/ackermann_cmd_in')
        self.declare_parameter('waypoint_cmd_topic', '/controller/waypoint_cmd')
        self.declare_parameter('lidar_cmd_topic', '/controller/lidar_cmd')
        self.declare_parameter('lane_cmd_topic', '/controller/lane_cmd')
        self.declare_parameter('ackermann_out_topic', '/ackermann_cmd_raw')
        self.declare_parameter('publish_rate_hz', 20.0)

        self.declare_parameter('status_topic', '/mode_manager/status')
        self.declare_parameter('status_rate_hz', 2.0)

        self.declare_parameter('enable_lidar_override', True)
        self.declare_parameter('lidar_override_sec', 0.25)

        # Fusion option: use LIDAR only to limit speed (slow/stop), while keeping
        # steering from lane/waypoint controller. This avoids steering fights.
        self.declare_parameter('enable_lidar_speed_cap', False)
        self.declare_parameter('lidar_speed_cap_sec', 0.5)

        self._mode = str(self.get_parameter('mode').value)
        self._wheelbase = float(self.get_parameter('wheelbase').value)
        self._max_steering_angle = float(self.get_parameter('max_steering_angle').value)
        self._max_speed = float(self.get_parameter('max_speed').value)
        self._frame_id = str(self.get_parameter('frame_id').value)
        self._publish_rate_hz = float(self.get_parameter('publish_rate_hz').value)

        self._status_topic = str(self.get_parameter('status_topic').value)
        self._status_rate_hz = float(self.get_parameter('status_rate_hz').value)

        self._enable_lidar_override = _coerce_bool(
            self.get_parameter('enable_lidar_override').value
        )
        self._lidar_override_sec = float(self.get_parameter('lidar_override_sec').value)

        self._enable_lidar_speed_cap = _coerce_bool(
            self.get_parameter('enable_lidar_speed_cap').value
        )
        self._lidar_speed_cap_sec = float(self.get_parameter('lidar_speed_cap_sec').value)

        self._topics = Topics(
            cmd_vel=str(self.get_parameter('cmd_vel_topic').value),
            ackermann_in=str(self.get_parameter('ackermann_in_topic').value),
            waypoint_cmd=str(self.get_parameter('waypoint_cmd_topic').value),
            lidar_cmd=str(self.get_parameter('lidar_cmd_topic').value),
            lane_cmd=str(self.get_parameter('lane_cmd_topic').value),
            ackermann_out=str(self.get_parameter('ackermann_out_topic').value),
        )

        self._publisher = self.create_publisher(
            AckermannDriveStamped, self._topics.ackermann_out, 10
        )
        self._status_pub = self.create_publisher(String, self._status_topic, 10)
        self._sub_cmd_vel = self.create_subscription(
            Twist, self._topics.cmd_vel, self._on_cmd_vel, 10
        )
        self._sub_ackermann = self.create_subscription(
            AckermannDriveStamped, self._topics.ackermann_in, self._on_ackermann_in, 10
        )
        self._sub_waypoint = self.create_subscription(
            AckermannDriveStamped, self._topics.waypoint_cmd, self._on_waypoint_cmd, 10
        )
        self._sub_lidar = self.create_subscription(
            AckermannDriveStamped, self._topics.lidar_cmd, self._on_lidar_cmd, 10
        )
        self._sub_lane = self.create_subscription(
            AckermannDriveStamped, self._topics.lane_cmd, self._on_lane_cmd, 10
        )

        self._last_cmd_vel: Optional[Twist] = None
        self._last_cmd_vel_time = 0.0

        self._last_ackermann_in: Optional[AckermannDriveStamped] = None
        self._last_ackermann_in_time = 0.0

        self._last_waypoint: Optional[AckermannDriveStamped] = None
        self._last_waypoint_time = 0.0

        self._last_lidar: Optional[AckermannDriveStamped] = None
        self._last_lidar_time = 0.0

        self._last_lane: Optional[AckermannDriveStamped] = None
        self._last_lane_time = 0.0

        publish_period = 1.0 / max(1.0, self._publish_rate_hz)
        self._timer = self.create_timer(publish_period, self._on_timer)

        status_period = 1.0 / max(0.2, self._status_rate_hz)
        self._status_timer = self.create_timer(status_period, self._publish_status)

        self.add_on_set_parameters_callback(self._on_set_parameters)

        self.get_logger().info(
            'mode_manager started '
            f"(mode={self._mode}, cmd_vel={self._topics.cmd_vel}, "
            f"ack_in={self._topics.ackermann_in}, "
            f"waypoint={self._topics.waypoint_cmd}, lidar={self._topics.lidar_cmd}, "
            f"lane={self._topics.lane_cmd}, out={self._topics.ackermann_out})"
        )

    def _age_sec(self, now: float, last_time: float) -> Optional[float]:
        if last_time <= 0.0:
            return None
        return max(0.0, float(now - last_time))

    def _effective_source(self, now: float) -> str:
        if self._mode in ('waypoint', 'lane') and self._lidar_override_active(now):
            return 'lidar_override'
        if self._mode in ('waypoint', 'lane') and self._lidar_speed_cap_active(now):
            return f'{self._mode}+lidar_speed_cap'
        return self._mode

    def _publish_status(self) -> None:
        now = time.monotonic()
        effective = self._effective_source(now)

        ages = {
            'cmd_vel': self._age_sec(now, self._last_cmd_vel_time),
            'ackermann_in': self._age_sec(now, self._last_ackermann_in_time),
            'waypoint': self._age_sec(now, self._last_waypoint_time),
            'lidar': self._age_sec(now, self._last_lidar_time),
            'lane': self._age_sec(now, self._last_lane_time),
        }

        # Keep it human-readable (single line) for quick `ros2 topic echo`.
        parts = [
            f"mode={self._mode}",
            f"effective={effective}",
            f"lidar_override={'1' if self._lidar_override_active(now) else '0'}",
            f"lidar_speed_cap={'1' if self._lidar_speed_cap_active(now) else '0'}",
        ]
        for k in ('cmd_vel', 'ackermann_in', 'waypoint', 'lidar', 'lane'):
            v = ages[k]
            parts.append(f"age_{k}={'-' if v is None else f'{v:.2f}'}")

        msg = String()
        msg.data = ' '.join(parts)
        self._status_pub.publish(msg)

    def _clamp(self, value: float, low: float, high: float) -> float:
        return max(low, min(high, value))

    def _twist_to_ackermann(self, msg: Twist) -> AckermannDriveStamped:
        speed = float(msg.linear.x)
        yaw_rate = float(msg.angular.z)

        speed = self._clamp(speed, -self._max_speed, self._max_speed)
        if abs(speed) < 1e-3:
            steering = 0.0
        else:
            # Bicycle model
            steering = float(math.atan(self._wheelbase * yaw_rate / speed))

        steering = self._clamp(steering, -self._max_steering_angle, self._max_steering_angle)

        out = AckermannDriveStamped()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = self._frame_id
        out.drive.speed = speed
        out.drive.steering_angle = steering
        return out

    def _publish(self, cmd: AckermannDriveStamped) -> None:
        self._publisher.publish(cmd)

    def _on_cmd_vel(self, msg: Twist) -> None:
        self._last_cmd_vel = msg
        self._last_cmd_vel_time = time.monotonic()

    def _on_ackermann_in(self, msg: AckermannDriveStamped) -> None:
        self._last_ackermann_in = msg
        self._last_ackermann_in_time = time.monotonic()

    def _on_waypoint_cmd(self, msg: AckermannDriveStamped) -> None:
        self._last_waypoint = msg
        self._last_waypoint_time = time.monotonic()

    def _on_lidar_cmd(self, msg: AckermannDriveStamped) -> None:
        self._last_lidar = msg
        self._last_lidar_time = time.monotonic()

    def _on_lane_cmd(self, msg: AckermannDriveStamped) -> None:
        self._last_lane = msg
        self._last_lane_time = time.monotonic()

    def _lidar_override_active(self, now: float) -> bool:
        if not self._enable_lidar_override:
            return False
        if self._last_lidar is None:
            return False
        if self._lidar_override_sec <= 0.0:
            return False
        return (now - self._last_lidar_time) <= self._lidar_override_sec

    def _lidar_speed_cap_active(self, now: float) -> bool:
        if not self._enable_lidar_speed_cap:
            return False
        if self._last_lidar is None:
            return False
        if self._lidar_speed_cap_sec <= 0.0:
            return False
        return (now - self._last_lidar_time) <= self._lidar_speed_cap_sec

    def _apply_lidar_speed_cap(
        self, base: AckermannDriveStamped, now: float
    ) -> AckermannDriveStamped:
        # Only cap forward motion.
        if not self._lidar_speed_cap_active(now):
            return base
        if self._last_lidar is None:
            return base

        base_speed = float(base.drive.speed)
        if base_speed <= 0.0:
            return base

        cap = float(self._last_lidar.drive.speed)
        if cap < 0.0:
            return base

        out = AckermannDriveStamped()
        out.header = base.header
        out.drive.speed = min(base_speed, cap)
        out.drive.steering_angle = float(base.drive.steering_angle)
        return out

    def _select_command(self, now: float) -> Optional[AckermannDriveStamped]:
        if self._mode in ('waypoint', 'lane') and self._lidar_override_active(now):
            return self._last_lidar

        if self._mode == 'manual':
            if self._last_cmd_vel is None:
                return None
            return self._twist_to_ackermann(self._last_cmd_vel)

        if self._mode == 'ackermann':
            return self._last_ackermann_in

        if self._mode == 'waypoint':
            if self._last_waypoint is None:
                return None
            return self._apply_lidar_speed_cap(self._last_waypoint, now)

        if self._mode == 'lidar':
            return self._last_lidar

        if self._mode == 'lane':
            if self._last_lane is None:
                return None
            return self._apply_lidar_speed_cap(self._last_lane, now)

        return None

    def _on_timer(self) -> None:
        cmd = self._select_command(time.monotonic())
        if cmd is None:
            return
        self._publish(cmd)

    def _on_set_parameters(self, params):
        # Keep this minimal; only 'mode' is supported for runtime switching today.
        new_mode = self._mode
        for p in params:
            if p.name == 'mode':
                new_mode = str(p.value)

        allowed = ('manual', 'ackermann', 'waypoint', 'lidar', 'lane')
        if new_mode not in allowed:
            return SetParametersResult(
                successful=False,
                reason=f"mode must be one of: {', '.join(allowed)}",
            )

        if new_mode != self._mode:
            self._mode = new_mode
            self.get_logger().info(f'mode switched to: {self._mode}')

        return SetParametersResult(successful=True)


def main(args: Optional[list[str]] = None) -> None:
    rclpy.init(args=args)
    node = ModeManager()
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
