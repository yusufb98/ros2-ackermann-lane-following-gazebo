import math

import rclpy
from rclpy.node import Node

from ackermann_msgs.msg import AckermannDriveStamped
from geometry_msgs.msg import Twist


class AckermannToTwist(Node):
    """
    Convert AckermannDriveStamped to geometry_msgs/Twist.

    This is mainly useful for Gazebo Sim integrations where the vehicle control
    system consumes a Twist command.
    """

    def __init__(self) -> None:
        super().__init__('ackermann_to_twist')

        self.declare_parameter('input_topic', '/ackermann_cmd')
        self.declare_parameter('output_topic', '/model/automated_car/cmd_vel')
        self.declare_parameter('wheelbase_m', 0.30)
        self.declare_parameter('max_yaw_rate_rad_s', 3.0)

        input_topic = str(self.get_parameter('input_topic').value)
        output_topic = str(self.get_parameter('output_topic').value)
        self._wheelbase_m = float(self.get_parameter('wheelbase_m').value)
        self._max_yaw_rate = float(self.get_parameter('max_yaw_rate_rad_s').value)

        self._publisher = self.create_publisher(Twist, output_topic, 10)
        self._subscription = self.create_subscription(
            AckermannDriveStamped, input_topic, self._on_cmd, 10
        )

        self.get_logger().info(
            f'ackermann_to_twist started: {input_topic} -> {output_topic} '
            f'(wheelbase_m={self._wheelbase_m})'
        )

    def _on_cmd(self, msg: AckermannDriveStamped) -> None:
        v = float(msg.drive.speed)
        steering_angle = float(msg.drive.steering_angle)

        out = Twist()
        out.linear.x = v

        if abs(self._wheelbase_m) < 1e-6:
            out.angular.z = 0.0
        else:
            yaw_rate = v * math.tan(steering_angle) / self._wheelbase_m
            out.angular.z = float(
                max(-self._max_yaw_rate, min(self._max_yaw_rate, yaw_rate))
            )

        self._publisher.publish(out)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = AckermannToTwist()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            # rclpy can be shutdown already (e.g. by launch signal handling).
            pass
