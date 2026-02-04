import math
from typing import Optional

import rclpy
from rclpy.node import Node
from rclpy._rclpy_pybind11 import RCLError

from ackermann_msgs.msg import AckermannDriveStamped
from geometry_msgs.msg import Twist


class CmdVelToAckermann(Node):
    def __init__(self) -> None:
        super().__init__('cmd_vel_to_ackermann')

        self.declare_parameter('wheelbase', 0.33)
        self.declare_parameter('max_steering_angle', 0.6)
        self.declare_parameter('max_speed', 3.0)
        self.declare_parameter('frame_id', 'base_link')
        self.declare_parameter('input_topic', '/cmd_vel')
        self.declare_parameter('output_topic', '/ackermann_cmd_raw')

        self._wheelbase = float(self.get_parameter('wheelbase').value)
        self._max_steering_angle = float(self.get_parameter('max_steering_angle').value)
        self._max_speed = float(self.get_parameter('max_speed').value)
        self._frame_id = str(self.get_parameter('frame_id').value)

        input_topic = str(self.get_parameter('input_topic').value)
        output_topic = str(self.get_parameter('output_topic').value)

        self._publisher = self.create_publisher(AckermannDriveStamped, output_topic, 10)
        self._subscription = self.create_subscription(Twist, input_topic, self._on_cmd_vel, 10)

        self.get_logger().info(
            f'cmd_vel_to_ackermann started: {input_topic} -> {output_topic} '
            f'(wheelbase={self._wheelbase}, max_steer={self._max_steering_angle}, '
            f'max_speed={self._max_speed})'
        )

    def _clamp(self, value: float, low: float, high: float) -> float:
        return max(low, min(high, value))

    def _compute_steering_angle(self, speed: float, yaw_rate: float) -> float:
        # Bicycle model: yaw_rate = v / L * tan(delta)  => delta = atan(L * yaw_rate / v)
        if abs(speed) < 1e-3:
            return 0.0
        return math.atan(self._wheelbase * yaw_rate / speed)

    def _on_cmd_vel(self, msg: Twist) -> None:
        speed = float(msg.linear.x)
        yaw_rate = float(msg.angular.z)

        speed = self._clamp(speed, -self._max_speed, self._max_speed)
        steering_angle = self._compute_steering_angle(speed, yaw_rate)
        steering_angle = self._clamp(
            steering_angle, -self._max_steering_angle, self._max_steering_angle
        )

        out = AckermannDriveStamped()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = self._frame_id
        out.drive.speed = speed
        out.drive.steering_angle = steering_angle

        self._publisher.publish(out)


def main(args: Optional[list[str]] = None) -> None:
    rclpy.init(args=args)
    node = CmdVelToAckermann()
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
