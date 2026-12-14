import math
import time

from geometry_msgs.msg import Point
from nav2_msgs.msg import ParticleCloud
from nav_msgs.msg import OccupancyGrid
import rclpy
from rclpy.node import Node
from rclpy.qos import (
    DurabilityPolicy,
    HistoryPolicy,
    QoSProfile,
    ReliabilityPolicy,
    qos_profile_sensor_data,
)
from std_srvs.srv import Empty
from visualization_msgs.msg import Marker


class AmclHelperNode(Node):
    def __init__(self) -> None:
        super().__init__('amcl_helper_node')

        self.declare_parameter('auto_global_localization', True)
        self.declare_parameter('global_loc_delay', 0.5)
        self.declare_parameter('max_particles_vis', 500)
        self.declare_parameter('marker_style', 'ticks')  # 'ticks' or 'points'
        self.declare_parameter('tick_length', 0.045)

        self._auto_global_loc = bool(
            self.get_parameter('auto_global_localization').value
        )
        self._global_loc_delay = float(
            self.get_parameter('global_loc_delay').value
        )
        self._max_particles_vis = int(
            self.get_parameter('max_particles_vis').value
        )
        self._marker_style = str(
            self.get_parameter('marker_style').value
        ).lower()
        self._tick_length = float(self.get_parameter('tick_length').value)

        self._map_received = False
        self._ready_since: float | None = None
        self._global_loc_in_flight = False
        self._global_loc_done = False

        self._marker_pub = self.create_publisher(
            Marker, 'particle_cloud_markers', 10
        )
        self.create_subscription(
            ParticleCloud,
            'particle_cloud',
            self._on_particle_cloud,
            qos_profile_sensor_data,
        )

        if self._auto_global_loc:
            map_qos = QoSProfile(
                history=HistoryPolicy.KEEP_LAST,
                depth=1,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
            )
            self.create_subscription(
                OccupancyGrid, 'map', self._on_map, map_qos
            )
            self._global_loc_client = self.create_client(
                Empty, 'reinitialize_global_localization'
            )
            self._init_timer = self.create_timer(0.2, self._on_init_timer)

    def _on_map(self, _msg: OccupancyGrid) -> None:
        self._map_received = True

    def _on_init_timer(self) -> None:
        if self._global_loc_done or self._global_loc_in_flight:
            return
        if not self._map_received or not self._global_loc_client.service_is_ready():
            return

        now = time.monotonic()
        if self._ready_since is None:
            self._ready_since = now
            return
        if (now - self._ready_since) < self._global_loc_delay:
            return

        self._global_loc_in_flight = True
        future = self._global_loc_client.call_async(Empty.Request())
        future.add_done_callback(self._on_global_loc_response)

    def _on_global_loc_response(self, future) -> None:
        self._global_loc_in_flight = False
        try:
            future.result()
        except Exception as exc:
            self.get_logger().warning(
                f'Global localization service call failed, retrying: {exc}'
            )
            self._ready_since = time.monotonic()
            return

        self._global_loc_done = True
        self._init_timer.cancel()
        self.get_logger().info('Triggered AMCL global localization')

    def _on_particle_cloud(self, msg: ParticleCloud) -> None:
        particles = msg.particles
        if (
            self._max_particles_vis > 0
            and len(particles) > self._max_particles_vis
        ):
            step = max(1, len(particles) // self._max_particles_vis)
            particles = particles[::step]

        marker = Marker()
        marker.header = msg.header
        marker.ns = 'amcl_particles'
        marker.id = 0
        marker.action = Marker.ADD
        marker.pose.orientation.w = 1.0
        marker.color.r = 0.10
        marker.color.g = 0.78
        marker.color.b = 1.00
        marker.color.a = 0.75

        z = 0.02
        if self._marker_style == 'points':
            marker.type = Marker.POINTS
            marker.scale.x = 0.015
            marker.scale.y = 0.015
            marker.points = [
                Point(
                    x=p.pose.position.x,
                    y=p.pose.position.y,
                    z=z,
                )
                for p in particles
            ]
        else:
            marker.type = Marker.LINE_LIST
            marker.scale.x = 0.005
            points: list[Point] = []
            length = self._tick_length
            for p in particles:
                px = p.pose.position.x
                py = p.pose.position.y
                q = p.pose.orientation
                yaw = math.atan2(
                    2.0 * (q.w * q.z + q.x * q.y),
                    1.0 - 2.0 * (q.y * q.y + q.z * q.z),
                )
                points.append(Point(x=px, y=py, z=z))
                points.append(
                    Point(
                        x=px + length * math.cos(yaw),
                        y=py + length * math.sin(yaw),
                        z=z,
                    )
                )
            marker.points = points

        self._marker_pub.publish(marker)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = AmclHelperNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
