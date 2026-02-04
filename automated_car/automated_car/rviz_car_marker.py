from __future__ import annotations

from typing import Optional

import rclpy
from rclpy.node import Node
from rclpy._rclpy_pybind11 import RCLError

from nav_msgs.msg import Odometry
from geometry_msgs.msg import Point
from visualization_msgs.msg import Marker
from visualization_msgs.msg import MarkerArray


class RvizCarMarker(Node):
    def __init__(self) -> None:
        super().__init__('rviz_car_marker')

        self.declare_parameter('odom_topic', '/odom')
        self.declare_parameter('frame_id', 'odom')
        self.declare_parameter('namespace', 'automated_car')

        # Visual dimensions (match model.sdf roughly)
        self.declare_parameter('body_length', 0.42)
        self.declare_parameter('body_width', 0.24)
        self.declare_parameter('body_height', 0.08)

        self.declare_parameter('wheel_radius', 0.05)
        self.declare_parameter('wheel_width', 0.03)
        self.declare_parameter('wheelbase', 0.30)
        self.declare_parameter('wheel_separation', 0.20)

        self.declare_parameter('velocity_arrow_scale', 0.6)

        self.declare_parameter('publish_rate_hz', 20.0)

        self._odom_topic = str(self.get_parameter('odom_topic').value)
        self._frame_id = str(self.get_parameter('frame_id').value)
        self._ns = str(self.get_parameter('namespace').value)

        self._L = float(self.get_parameter('body_length').value)
        self._W = float(self.get_parameter('body_width').value)
        self._H = float(self.get_parameter('body_height').value)

        self._wr = float(self.get_parameter('wheel_radius').value)
        self._ww = float(self.get_parameter('wheel_width').value)
        self._wheelbase = float(self.get_parameter('wheelbase').value)
        self._sep = float(self.get_parameter('wheel_separation').value)

        self._vel_scale = float(self.get_parameter('velocity_arrow_scale').value)

        self._pub_rate = float(self.get_parameter('publish_rate_hz').value)

        self._pose_xyz = (0.0, 0.0, 0.0)
        self._pose_q = (0.0, 0.0, 0.0, 1.0)
        self._vel_xy = (0.0, 0.0)
        self._last_stamp = None

        self._pub = self.create_publisher(MarkerArray, '/automated_car/markers', 10)
        self._sub = self.create_subscription(Odometry, self._odom_topic, self._on_odom, 20)

        period = 1.0 / max(1.0, self._pub_rate)
        self._timer = self.create_timer(period, self._on_timer)

        self.get_logger().info(
            f'publishing RViz markers on /automated_car/markers from {self._odom_topic}'
        )

    def _on_odom(self, msg: Odometry) -> None:
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        self._pose_xyz = (float(p.x), float(p.y), float(p.z))
        self._pose_q = (float(q.x), float(q.y), float(q.z), float(q.w))
        v = msg.twist.twist.linear
        self._vel_xy = (float(v.x), float(v.y))
        self._last_stamp = msg.header.stamp

    def _mk(self, mid: int, mtype: int) -> Marker:
        m = Marker()
        m.header.frame_id = self._frame_id
        if self._last_stamp is not None:
            m.header.stamp = self._last_stamp
        m.ns = self._ns
        m.id = mid
        m.type = mtype
        m.action = Marker.ADD
        return m

    def _on_timer(self) -> None:
        x, y, z = self._pose_xyz
        qx, qy, qz, qw = self._pose_q
        vx, vy = self._vel_xy

        arr = MarkerArray()

        # Body
        body = self._mk(0, Marker.CUBE)
        body.pose.position.x = x
        body.pose.position.y = y
        body.pose.position.z = z + (self._wr + 0.02)
        body.pose.orientation.x = qx
        body.pose.orientation.y = qy
        body.pose.orientation.z = qz
        body.pose.orientation.w = qw
        body.scale.x = self._L
        body.scale.y = self._W
        body.scale.z = self._H
        body.color.r = 0.10
        body.color.g = 0.20
        body.color.b = 0.55
        body.color.a = 0.9
        arr.markers.append(body)

        # Cabin
        cabin = self._mk(10, Marker.CUBE)
        cabin.pose.position.x = x - 0.05
        cabin.pose.position.y = y
        cabin.pose.position.z = z + (self._wr + 0.02) + 0.04
        cabin.pose.orientation.x = qx
        cabin.pose.orientation.y = qy
        cabin.pose.orientation.z = qz
        cabin.pose.orientation.w = qw
        cabin.scale.x = 0.18
        cabin.scale.y = 0.20
        cabin.scale.z = 0.07
        cabin.color.r = 0.10
        cabin.color.g = 0.20
        cabin.color.b = 0.55
        cabin.color.a = 0.9
        arr.markers.append(cabin)

        # Windshield
        glass = self._mk(11, Marker.CUBE)
        glass.pose.position.x = x + 0.03
        glass.pose.position.y = y
        glass.pose.position.z = z + (self._wr + 0.02) + 0.06
        glass.pose.orientation.x = qx
        glass.pose.orientation.y = qy
        glass.pose.orientation.z = qz
        glass.pose.orientation.w = qw
        glass.scale.x = 0.12
        glass.scale.y = 0.19
        glass.scale.z = 0.03
        glass.color.r = 0.05
        glass.color.g = 0.08
        glass.color.b = 0.12
        glass.color.a = 0.55
        arr.markers.append(glass)

        # Bumpers
        fb = self._mk(12, Marker.CUBE)
        fb.pose.position.x = x + 0.22
        fb.pose.position.y = y
        fb.pose.position.z = z + (self._wr + 0.02) - 0.02
        fb.pose.orientation.x = qx
        fb.pose.orientation.y = qy
        fb.pose.orientation.z = qz
        fb.pose.orientation.w = qw
        fb.scale.x = 0.03
        fb.scale.y = 0.24
        fb.scale.z = 0.04
        fb.color.r = 0.10
        fb.color.g = 0.10
        fb.color.b = 0.10
        fb.color.a = 0.9
        arr.markers.append(fb)

        rb = self._mk(13, Marker.CUBE)
        rb.pose.position.x = x - 0.22
        rb.pose.position.y = y
        rb.pose.position.z = z + (self._wr + 0.02) - 0.02
        rb.pose.orientation.x = qx
        rb.pose.orientation.y = qy
        rb.pose.orientation.z = qz
        rb.pose.orientation.w = qw
        rb.scale.x = 0.03
        rb.scale.y = 0.24
        rb.scale.z = 0.04
        rb.color.r = 0.10
        rb.color.g = 0.10
        rb.color.b = 0.10
        rb.color.a = 0.9
        arr.markers.append(rb)

        # Headlights
        for idx, hy in enumerate((+0.085, -0.085), start=0):
            h = self._mk(20 + idx, Marker.SPHERE)
            h.pose.position.x = x + 0.225
            h.pose.position.y = y + hy
            h.pose.position.z = z + (self._wr + 0.02) - 0.005
            h.pose.orientation.x = qx
            h.pose.orientation.y = qy
            h.pose.orientation.z = qz
            h.pose.orientation.w = qw
            h.scale.x = 0.03
            h.scale.y = 0.03
            h.scale.z = 0.03
            h.color.r = 0.95
            h.color.g = 0.95
            h.color.b = 0.85
            h.color.a = 0.9
            arr.markers.append(h)

        # Wheels (as short cylinders; orientation is approximate)
        half_sep = 0.5 * self._sep
        half_wb = 0.5 * self._wheelbase

        wheel_positions = [
            (x + half_wb, y + half_sep, z + self._wr),
            (x + half_wb, y - half_sep, z + self._wr),
            (x - half_wb, y + half_sep, z + self._wr),
            (x - half_wb, y - half_sep, z + self._wr),
        ]

        for i, (wx, wy, wz) in enumerate(wheel_positions, start=1):
            w = self._mk(i, Marker.CYLINDER)
            w.pose.position.x = wx
            w.pose.position.y = wy
            w.pose.position.z = wz
            w.pose.orientation.x = qx
            w.pose.orientation.y = qy
            w.pose.orientation.z = qz
            w.pose.orientation.w = qw
            w.scale.x = 2.0 * self._wr
            w.scale.y = 2.0 * self._wr
            w.scale.z = self._ww
            w.color.r = 0.1
            w.color.g = 0.1
            w.color.b = 0.1
            w.color.a = 0.9
            arr.markers.append(w)

        # Velocity arrow (in odom frame)
        arrow = self._mk(30, Marker.ARROW)
        arrow.scale.x = 0.05  # shaft diameter
        arrow.scale.y = 0.10  # head diameter
        arrow.scale.z = 0.15  # head length
        arrow.color.r = 1.0
        arrow.color.g = 0.85
        arrow.color.b = 0.10
        arrow.color.a = 0.9
        arrow.pose.orientation.w = 1.0
        arrow.points = []
        p0 = Point()
        p0.x = x
        p0.y = y
        p0.z = z + (self._wr + 0.02) + 0.08
        p1 = Point()
        p1.x = x + vx * self._vel_scale
        p1.y = y + vy * self._vel_scale
        p1.z = p0.z
        arrow.points.append(p0)
        arrow.points.append(p1)
        arr.markers.append(arrow)

        self._pub.publish(arr)


def main(args: Optional[list[str]] = None) -> None:
    rclpy.init(args=args)
    node = RvizCarMarker()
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
