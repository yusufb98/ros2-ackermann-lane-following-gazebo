from __future__ import annotations

from typing import Optional

import yaml

import rclpy
from rclpy.node import Node
from rclpy._rclpy_pybind11 import RCLError
from rclpy.qos import DurabilityPolicy, QoSProfile

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path


class WaypointLoader(Node):
    def __init__(self) -> None:
        super().__init__('waypoint_loader')

        self.declare_parameter('yaml_path', '')
        self.declare_parameter('output_topic', '/waypoints')
        self.declare_parameter('frame_id', 'map')

        yaml_path = str(self.get_parameter('yaml_path').value)
        output_topic = str(self.get_parameter('output_topic').value)
        frame_id = str(self.get_parameter('frame_id').value)

        if not yaml_path:
            raise RuntimeError('Parameter yaml_path is required')

        qos = QoSProfile(depth=1)
        qos.durability = DurabilityPolicy.TRANSIENT_LOCAL

        self._publisher = self.create_publisher(Path, output_topic, qos)

        path_msg = self._load_yaml(yaml_path, frame_id)
        self._publisher.publish(path_msg)

        self.get_logger().info(
            f'waypoint_loader published {len(path_msg.poses)} points to '
            f'{output_topic} from {yaml_path}'
        )

    def _load_yaml(self, yaml_path: str, default_frame_id: str) -> Path:
        with open(yaml_path, 'r', encoding='utf-8') as f:
            data = yaml.safe_load(f)

        frame_id = str(data.get('frame_id', default_frame_id))
        points = data.get('points', [])

        msg = Path()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = frame_id

        for p in points:
            x = float(p[0])
            y = float(p[1])
            pose = PoseStamped()
            pose.header = msg.header
            pose.pose.position.x = x
            pose.pose.position.y = y
            pose.pose.position.z = 0.0
            pose.pose.orientation.w = 1.0
            msg.poses.append(pose)

        return msg


def main(args: Optional[list[str]] = None) -> None:
    rclpy.init(args=args)
    node: Optional[WaypointLoader] = None
    try:
        node = WaypointLoader()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        try:
            rclpy.shutdown()
        except RCLError:
            pass
