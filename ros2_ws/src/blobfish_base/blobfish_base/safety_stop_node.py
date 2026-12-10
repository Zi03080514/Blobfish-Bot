import math
import time
from typing import Sequence

from geometry_msgs.msg import Twist
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool
from visualization_msgs.msg import Marker, MarkerArray


def count_corridor_hits(
    ranges: Sequence[float],
    angle_min: float,
    angle_increment: float,
    range_min: float,
    range_max: float,
    min_valid_range: float,
    half_width: float,
    max_distance: float,
    rear: bool = False,
) -> int:
    lower_bound = max(range_min, min_valid_range)
    hits = 0
    for idx, dist in enumerate(ranges):
        if not math.isfinite(dist) or dist < lower_bound or dist > range_max:
            continue
        angle = angle_min + idx * angle_increment
        y = dist * math.sin(angle)
        if abs(y) > half_width:
            continue
        x = dist * math.cos(angle)
        in_corridor = (
            -max_distance < x < 0.0
            if rear
            else 0.0 < x < max_distance
        )
        if in_corridor:
            hits += 1
    return hits


class SafetyStopNode(Node):
    def __init__(self) -> None:
        super().__init__('safety_stop_node')

        self.declare_parameter('front_stop_distance', 0.40)
        self.declare_parameter('rear_stop_distance', 0.35)
        self.declare_parameter('clear_margin', 0.03)
        self.declare_parameter('corridor_half_width', 0.11)
        self.declare_parameter('min_valid_range', 0.10)
        self.declare_parameter('min_points', 2)
        self.declare_parameter('scan_timeout', 0.5)

        self._front_stop_dist = float(self.get_parameter('front_stop_distance').value)
        self._rear_stop_dist = float(self.get_parameter('rear_stop_distance').value)
        self._clear_margin = float(self.get_parameter('clear_margin').value)
        self._half_width = float(self.get_parameter('corridor_half_width').value)
        self._min_valid_range = float(self.get_parameter('min_valid_range').value)
        self._min_points = int(self.get_parameter('min_points').value)
        self._scan_timeout = float(self.get_parameter('scan_timeout').value)

        self._front_blocked = False
        self._rear_blocked = False
        self._last_scan_time = 0.0
        self._stale_warned = False
        self._last_cmd: Twist | None = None
        self._last_cmd_time = 0.0

        self._cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self._blocked_pub = self.create_publisher(Bool, 'obstacle_blocked', 10)
        self._zone_pub = self.create_publisher(MarkerArray, 'safety_zone', 10)

        self.create_subscription(
            LaserScan, 'scan', self._on_scan, qos_profile_sensor_data
        )
        self.create_subscription(Twist, 'cmd_vel_raw', self._on_cmd_vel, 10)

    def _make_zone_marker(
        self,
        stamp,
        frame_id: str,
        marker_id: int,
        x_min: float,
        x_max: float,
        blocked: bool,
    ) -> Marker:
        marker = Marker()
        marker.header.stamp = stamp
        marker.header.frame_id = frame_id
        marker.ns = 'safety_zone'
        marker.id = marker_id
        marker.type = Marker.CUBE
        marker.action = Marker.ADD
        marker.pose.position.x = 0.5 * (x_min + x_max)
        marker.pose.position.y = 0.0
        marker.pose.position.z = 0.0
        marker.pose.orientation.w = 1.0
        marker.scale.x = max(0.01, x_max - x_min)
        marker.scale.y = 2.0 * self._half_width
        marker.scale.z = 0.02
        if blocked:
            marker.color.r = 0.95
            marker.color.g = 0.15
            marker.color.b = 0.15
            marker.color.a = 0.55
        else:
            marker.color.r = 0.1
            marker.color.g = 0.85
            marker.color.b = 0.2
            marker.color.a = 0.35
        return marker

    def _on_scan(self, msg: LaserScan) -> None:
        front_thresh = (
            self._front_stop_dist + self._clear_margin
            if self._front_blocked
            else self._front_stop_dist
        )
        rear_thresh = (
            self._rear_stop_dist + self._clear_margin
            if self._rear_blocked
            else self._rear_stop_dist
        )

        front_hits = count_corridor_hits(
            msg.ranges,
            msg.angle_min,
            msg.angle_increment,
            msg.range_min,
            msg.range_max,
            self._min_valid_range,
            self._half_width,
            front_thresh,
            rear=False,
        )
        rear_hits = count_corridor_hits(
            msg.ranges,
            msg.angle_min,
            msg.angle_increment,
            msg.range_min,
            msg.range_max,
            self._min_valid_range,
            self._half_width,
            rear_thresh,
            rear=True,
        )

        now = time.monotonic()
        self._front_blocked = front_hits >= self._min_points
        self._rear_blocked = rear_hits >= self._min_points
        self._last_scan_time = now
        self._stale_warned = False

        frame_id = msg.header.frame_id or 'laser'
        zones = MarkerArray()
        zones.markers = [
            self._make_zone_marker(
                msg.header.stamp,
                frame_id,
                0,
                self._min_valid_range,
                self._front_stop_dist,
                self._front_blocked,
            ),
            self._make_zone_marker(
                msg.header.stamp,
                frame_id,
                1,
                -self._rear_stop_dist,
                -self._min_valid_range,
                self._rear_blocked,
            ),
        ]
        self._zone_pub.publish(zones)

        if (
            self._last_cmd is not None
            and (now - self._last_cmd_time) <= self._scan_timeout
            and (
                (self._last_cmd.linear.x > 0.0 and self._front_blocked)
                or (self._last_cmd.linear.x < 0.0 and self._rear_blocked)
            )
        ):
            self._publish_filtered(self._last_cmd, now)

    def _on_cmd_vel(self, msg: Twist) -> None:
        now = time.monotonic()
        self._last_cmd = msg
        self._last_cmd_time = now
        self._publish_filtered(msg, now)

    def _publish_filtered(self, msg: Twist, now: float) -> None:
        fresh = (
            self._last_scan_time > 0.0
            and (now - self._last_scan_time) <= self._scan_timeout
        )
        if not fresh and not self._stale_warned:
            self.get_logger().warning(
                'No fresh /scan data; safety stop is passing /cmd_vel_raw through'
            )
            self._stale_warned = True

        out = Twist()
        out.linear.x = msg.linear.x
        out.linear.y = msg.linear.y
        out.linear.z = msg.linear.z
        out.angular.x = msg.angular.x
        out.angular.y = msg.angular.y
        out.angular.z = msg.angular.z

        blocked = False
        if fresh:
            if out.linear.x > 0.0 and self._front_blocked:
                out.linear.x = 0.0
                blocked = True
            elif out.linear.x < 0.0 and self._rear_blocked:
                out.linear.x = 0.0
                blocked = True

        self._cmd_pub.publish(out)
        self._blocked_pub.publish(Bool(data=blocked))


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SafetyStopNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
