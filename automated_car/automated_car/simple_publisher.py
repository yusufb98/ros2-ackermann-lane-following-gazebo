from rclpy.node import Node
import rclpy

from std_msgs.msg import String


class SimplePublisher(Node):
    def __init__(self) -> None:
        super().__init__('automated_car_simple_publisher')
        self._publisher = self.create_publisher(String, 'automated_car/chatter', 10)
        self._count = 0
        self._timer = self.create_timer(1.0, self._on_timer)

    def _on_timer(self) -> None:
        msg = String()
        msg.data = f'hello from automated_car ({self._count})'
        self._publisher.publish(msg)
        self.get_logger().info(msg.data)
        self._count += 1


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SimplePublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
