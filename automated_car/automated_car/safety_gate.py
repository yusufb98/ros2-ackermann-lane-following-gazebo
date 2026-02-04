from __future__ import annotations

import time
from typing import Optional

import rclpy
from rclpy.node import Node
from rclpy._rclpy_pybind11 import RCLError

from ackermann_msgs.msg import AckermannDriveStamped
from std_msgs.msg import Bool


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


class SafetyGate(Node):
    def __init__(self) -> None:
        super().__init__('safety_gate')

        self.declare_parameter('input_topic', '/ackermann_cmd_raw')
        self.declare_parameter('output_topic', '/ackermann_cmd')
        self.declare_parameter('e_stop_topic', '/e_stop')
        self.declare_parameter('timeout_sec', 0.5)
        self.declare_parameter('max_steering_angle', 0.6)
        self.declare_parameter('max_speed', 3.0)
        self.declare_parameter('zero_steering_on_stop', True)
        self.declare_parameter('frame_id', 'base_link')

        self._timeout_sec = float(self.get_parameter('timeout_sec').value)
        self._max_steering_angle = float(self.get_parameter('max_steering_angle').value)
        self._max_speed = float(self.get_parameter('max_speed').value)
        self._zero_steering_on_stop = _coerce_bool(
            self.get_parameter('zero_steering_on_stop').value
        )
        self._frame_id = str(self.get_parameter('frame_id').value)

        input_topic = str(self.get_parameter('input_topic').value)
        output_topic = str(self.get_parameter('output_topic').value)
        e_stop_topic = str(self.get_parameter('e_stop_topic').value)

        self._publisher = self.create_publisher(AckermannDriveStamped, output_topic, 10)
        self._sub_cmd = self.create_subscription(
            AckermannDriveStamped, input_topic, self._on_cmd, 10
        )
        self._sub_estop = self.create_subscription(Bool, e_stop_topic, self._on_estop, 10)

        self._e_stop = False
        self._last_cmd_time = 0.0
        self._last_cmd: Optional[AckermannDriveStamped] = None

        self._timer = self.create_timer(0.05, self._on_timer)

        self.get_logger().info(
            f'safety_gate started: {input_topic} -> {output_topic} '
            f'(timeout={self._timeout_sec}s, e_stop={e_stop_topic})'
        )

    def _clamp(self, value: float, low: float, high: float) -> float:
        return max(low, min(high, value))

    def _on_estop(self, msg: Bool) -> None:
        self._e_stop = bool(msg.data)

    def _on_cmd(self, msg: AckermannDriveStamped) -> None:
        self._last_cmd_time = time.monotonic()
        self._last_cmd = msg

    def _make_stop_cmd(self) -> AckermannDriveStamped:
        out = AckermannDriveStamped()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = self._frame_id
        out.drive.speed = 0.0
        out.drive.steering_angle = 0.0
        return out

    def _publish_safe(self, cmd: AckermannDriveStamped) -> None:
        out = AckermannDriveStamped()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = self._frame_id

        out.drive.speed = float(cmd.drive.speed)
        out.drive.steering_angle = float(cmd.drive.steering_angle)

        out.drive.speed = self._clamp(out.drive.speed, -self._max_speed, self._max_speed)
        out.drive.steering_angle = self._clamp(
            out.drive.steering_angle,
            -self._max_steering_angle,
            self._max_steering_angle,
        )

        if self._e_stop:
            out.drive.speed = 0.0
            if self._zero_steering_on_stop:
                out.drive.steering_angle = 0.0

        self._publisher.publish(out)

    def _on_timer(self) -> None:
        now = time.monotonic()

        if self._last_cmd is None:
            self._publisher.publish(self._make_stop_cmd())
            return

        if self._timeout_sec > 0.0 and (now - self._last_cmd_time) > self._timeout_sec:
            self._publisher.publish(self._make_stop_cmd())
            return

        self._publish_safe(self._last_cmd)


def main(args: Optional[list[str]] = None) -> None:
    rclpy.init(args=args)
    node = SafetyGate()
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
