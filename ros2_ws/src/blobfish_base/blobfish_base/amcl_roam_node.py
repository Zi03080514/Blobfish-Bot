import math
import time
from typing import Sequence

from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String


def _normalize_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def _sector_distances(
    ranges: Sequence[float],
    angle_min: float,
    angle_increment: float,
    range_min: float,
    range_max: float,
    min_valid_range: float,
    front_half_rad: float,
    side_max_rad: float,
) -> tuple[float, float, float]:
    lower = max(range_min, min_valid_range)
    front_vals: list[float] = []
    left_vals: list[float] = []
    right_vals: list[float] = []

    for idx, dist in enumerate(ranges):
        if not math.isfinite(dist) or dist < lower or dist > range_max:
            continue
        ang = _normalize_angle(angle_min + idx * angle_increment)
        if abs(ang) <= front_half_rad:
            front_vals.append(dist)
        elif front_half_rad < ang <= side_max_rad:
            left_vals.append(dist)
        elif -side_max_rad <= ang < -front_half_rad:
            right_vals.append(dist)

    def _near_dist(vals: list[float]) -> float:
        if not vals:
            return range_max
        vals.sort()
        # Skip 1-2 isolated noisy readings while staying responsive to real walls.
        return vals[min(2, len(vals) - 1)]

    def _open_dist(vals: list[float]) -> float:
        if not vals:
            return range_max
        vals.sort()
        return vals[len(vals) // 2]

    return _near_dist(front_vals), _open_dist(left_vals), _open_dist(right_vals)


class AmclRoamNode(Node):
    STATE_WAITING = 'WAITING'
    STATE_FORWARD = 'FORWARD'
    STATE_TURN = 'TURN'
    STATE_LOCALIZED = 'LOCALIZED'

    def __init__(self) -> None:
        super().__init__('amcl_roam_node')

        self.declare_parameter('control_rate_hz', 15.0)
        self.declare_parameter('startup_delay', 1.5)
        self.declare_parameter('scan_timeout', 0.5)
        self.declare_parameter('min_valid_range', 0.10)

        self.declare_parameter('front_half_angle_deg', 30.0)
        self.declare_parameter('side_max_angle_deg', 95.0)
        self.declare_parameter('turn_trigger_dist', 0.55)
        self.declare_parameter('turn_clear_dist', 0.68)
        self.declare_parameter('min_turn_time', 0.45)
        self.declare_parameter('max_turn_time', 4.0)

        self.declare_parameter('linear_speed', 0.16)
        self.declare_parameter('turn_speed', 0.60)
        self.declare_parameter('centering_gain', 0.25)
        self.declare_parameter('max_centering_wz', 0.20)

        self.declare_parameter('min_explore_time', 4.0)
        self.declare_parameter('min_amcl_updates', 5)
        self.declare_parameter('max_std_xy', 0.08)
        self.declare_parameter('max_std_yaw', 0.12)
        self.declare_parameter('converge_hold_time', 1.5)

        rate_hz = float(self.get_parameter('control_rate_hz').value)
        self._startup_delay = float(self.get_parameter('startup_delay').value)
        self._scan_timeout = float(self.get_parameter('scan_timeout').value)
        self._min_valid_range = float(self.get_parameter('min_valid_range').value)

        self._front_half_rad = math.radians(
            float(self.get_parameter('front_half_angle_deg').value)
        )
        self._side_max_rad = math.radians(
            float(self.get_parameter('side_max_angle_deg').value)
        )
        self._turn_trigger_dist = float(self.get_parameter('turn_trigger_dist').value)
        self._turn_clear_dist = float(self.get_parameter('turn_clear_dist').value)
        self._min_turn_time = float(self.get_parameter('min_turn_time').value)
        self._max_turn_time = float(self.get_parameter('max_turn_time').value)

        self._linear_speed = float(self.get_parameter('linear_speed').value)
        self._turn_speed = float(self.get_parameter('turn_speed').value)
        self._centering_gain = float(self.get_parameter('centering_gain').value)
        self._max_centering_wz = float(self.get_parameter('max_centering_wz').value)

        self._min_explore_time = float(self.get_parameter('min_explore_time').value)
        self._min_amcl_updates = int(self.get_parameter('min_amcl_updates').value)
        self._max_std_xy = float(self.get_parameter('max_std_xy').value)
        self._max_std_yaw = float(self.get_parameter('max_std_yaw').value)
        self._converge_hold_time = float(
            self.get_parameter('converge_hold_time').value
        )

        self._start_time = time.monotonic()
        self._explore_start_time: float | None = None
        self._state = self.STATE_WAITING
        self._turn_dir = 1.0
        self._turn_start_time = 0.0
        self._stop_ticks_remaining = 0

        self._front_dist = 0.0
        self._left_open = 0.0
        self._right_open = 0.0
        self._last_scan_time = 0.0
        self._obstacle_blocked = False
        self._last_blocked_time = 0.0

        self._amcl_updates = 0
        self._converged_since: float | None = None
        self._last_status_pub = 0.0

        self._cmd_pub = self.create_publisher(Twist, 'cmd_vel', 10)
        self._status_pub = self.create_publisher(String, 'robot_status', 10)

        self.create_subscription(
            LaserScan, 'scan', self._on_scan, qos_profile_sensor_data
        )
        self.create_subscription(
            PoseWithCovarianceStamped, 'amcl_pose', self._on_amcl_pose, 10
        )
        self.create_subscription(
            Bool, 'obstacle_blocked', self._on_blocked, 10
        )

        self.create_timer(1.0 / max(1.0, rate_hz), self._on_timer)
        self.get_logger().info('Autonomous roaming amcl_roam_node initialized')

    def _on_scan(self, msg: LaserScan) -> None:
        self._front_dist, self._left_open, self._right_open = _sector_distances(
            msg.ranges,
            msg.angle_min,
            msg.angle_increment,
            msg.range_min,
            msg.range_max,
            self._min_valid_range,
            self._front_half_rad,
            self._side_max_rad,
        )
        self._last_scan_time = time.monotonic()

    def _on_blocked(self, msg: Bool) -> None:
        self._obstacle_blocked = bool(msg.data)
        self._last_blocked_time = time.monotonic()

    def _on_amcl_pose(self, msg: PoseWithCovarianceStamped) -> None:
        if self._state == self.STATE_LOCALIZED:
            return

        self._amcl_updates += 1
        now = time.monotonic()
        if (
            self._explore_start_time is None
            or (now - self._explore_start_time) < self._min_explore_time
            or self._amcl_updates < self._min_amcl_updates
        ):
            self._converged_since = None
            return

        cov = msg.pose.covariance
        std_x = math.sqrt(max(0.0, float(cov[0])))
        std_y = math.sqrt(max(0.0, float(cov[7])))
        std_yaw = math.sqrt(max(0.0, float(cov[35])))

        within_thresh = (
            std_x <= self._max_std_xy
            and std_y <= self._max_std_xy
            and std_yaw <= self._max_std_yaw
        )
        if not within_thresh:
            self._converged_since = None
            return

        if self._converged_since is None:
            self._converged_since = now
            return

        if (now - self._converged_since) >= self._converge_hold_time:
            self._state = self.STATE_LOCALIZED
            self._stop_ticks_remaining = 5
            pos = msg.pose.pose.position
            q = msg.pose.pose.orientation
            yaw_deg = math.degrees(
                math.atan2(
                    2.0 * (q.w * q.z + q.x * q.y),
                    1.0 - 2.0 * (q.y * q.y + q.z * q.z),
                )
            )
            self.get_logger().info(
                f'AMCL converged: pose=({pos.x:.2f}, {pos.y:.2f}, {yaw_deg:.1f} deg), '
                f'std=({std_x:.3f} m, {std_y:.3f} m, {std_yaw:.3f} rad). Stopping.'
            )

    def _publish_status(self, now: float) -> None:
        if (now - self._last_status_pub) < 1.0:
            return
        self._last_status_pub = now
        label = (
            'LOCALIZED'
            if self._state == self.STATE_LOCALIZED
            else 'LOCALIZING'
        )
        self._status_pub.publish(String(data=label))

    def _enter_turn(self, now: float) -> None:
        self._turn_dir = 1.0 if self._left_open >= self._right_open else -1.0
        self._turn_start_time = now
        self._state = self.STATE_TURN

    def _on_timer(self) -> None:
        now = time.monotonic()
        self._publish_status(now)

        if self._state == self.STATE_LOCALIZED:
            if self._stop_ticks_remaining > 0:
                self._cmd_pub.publish(Twist())
                self._stop_ticks_remaining -= 1
            return

        scan_fresh = (
            self._last_scan_time > 0.0
            and (now - self._last_scan_time) <= self._scan_timeout
        )
        if not scan_fresh or (now - self._start_time) < self._startup_delay:
            self._cmd_pub.publish(Twist())
            return

        blocked = (
            self._obstacle_blocked
            and (now - self._last_blocked_time) <= 0.5
        )

        if self._state == self.STATE_WAITING:
            self._explore_start_time = now
            self._state = self.STATE_FORWARD
            self.get_logger().info('Starting autonomous roaming for AMCL')

        cmd = Twist()
        if self._state == self.STATE_FORWARD:
            if blocked or self._front_dist <= self._turn_trigger_dist:
                self._enter_turn(now)
                cmd.angular.z = self._turn_dir * self._turn_speed
            else:
                cmd.linear.x = self._linear_speed
                side_diff = min(self._left_open, 1.5) - min(self._right_open, 1.5)
                wz = self._centering_gain * side_diff
                cmd.angular.z = max(
                    -self._max_centering_wz, min(self._max_centering_wz, wz)
                )
        elif self._state == self.STATE_TURN:
            elapsed = now - self._turn_start_time
            clear_to_exit = (
                not blocked
                and elapsed >= self._min_turn_time
                and (
                    self._front_dist >= self._turn_clear_dist
                    or (
                        elapsed >= self._max_turn_time
                        and self._front_dist > self._turn_trigger_dist
                    )
                )
            )
            if clear_to_exit:
                self._state = self.STATE_FORWARD
                cmd.linear.x = self._linear_speed
            else:
                cmd.angular.z = self._turn_dir * self._turn_speed

        self._cmd_pub.publish(cmd)

    def destroy_node(self) -> bool:
        try:
            self._cmd_pub.publish(Twist())
        except Exception:
            pass
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = AmclRoamNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
