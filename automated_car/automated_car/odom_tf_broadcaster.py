from __future__ import annotations

from typing import Optional

import rclpy
from rclpy.node import Node
from rclpy._rclpy_pybind11 import RCLError

from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from tf2_ros import TransformBroadcaster


class OdomTfBroadcaster(Node):
    def __init__(self) -> None:
        super().__init__('odom_tf_broadcaster')

        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('parent_frame', 'odom')
        self.declare_parameter('child_frame', 'base_link')

        odom_topic = str(self.get_parameter('odom_topic').value)
        self._parent = str(self.get_parameter('parent_frame').value)
        self._child = str(self.get_parameter('child_frame').value)

        self._br = TransformBroadcaster(self)
        self._sub = self.create_subscription(Odometry, odom_topic, self._on_odom, 20)

        self.get_logger().info(f'publishing TF: {self._parent} -> {self._child} from {odom_topic}')

    def _on_odom(self, msg: Odometry) -> None:
        t = TransformStamped()
        t.header.stamp = msg.header.stamp
        t.header.frame_id = self._parent
        t.child_frame_id = self._child

        t.transform.translation.x = float(msg.pose.pose.position.x)
        t.transform.translation.y = float(msg.pose.pose.position.y)
        t.transform.translation.z = float(msg.pose.pose.position.z)

        t.transform.rotation = msg.pose.pose.orientation

        self._br.sendTransform(t)


def main(args: Optional[list[str]] = None) -> None:
    rclpy.init(args=args)
    node = OdomTfBroadcaster()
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
