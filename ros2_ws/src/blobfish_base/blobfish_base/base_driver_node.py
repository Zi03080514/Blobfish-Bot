import math
import threading
import time

from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from std_msgs.msg import Float32
from tf2_ros import TransformBroadcaster

from blobfish_base.robot_comm import RobotSerialComm, RobotStatus


def normalize_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


class BaseDriverNode(Node):
    def __init__(self) -> None:
        super().__init__('base_driver_node')

        self.declare_parameter('port', '/dev/ttyAMA0')
        self.declare_parameter('baudrate', 115200)
        self.declare_parameter('tx_rate_hz', 100.0)
        self.declare_parameter('cmd_vel_timeout', 0.5)
        self.declare_parameter('use_imu_yaw', True)
        self.declare_parameter('wheel_separation', 0.188)
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('publish_tf', True)

        port = self.get_parameter('port').value
        baudrate = int(self.get_parameter('baudrate').value)
        tx_rate_hz = float(self.get_parameter('tx_rate_hz').value)
        self._cmd_timeout = float(self.get_parameter('cmd_vel_timeout').value)
        self._use_imu_yaw = bool(self.get_parameter('use_imu_yaw').value)
        self._wheel_separation = float(self.get_parameter('wheel_separation').value)
        self._odom_frame = str(self.get_parameter('odom_frame').value)
        self._base_frame = str(self.get_parameter('base_frame').value)
        self._publish_tf = bool(self.get_parameter('publish_tf').value)

        self._state_lock = threading.Lock()
        self._target_vx = 0.0
        self._target_wz = 0.0
        self._last_cmd_time = 0.0

        self._x = 0.0
        self._y = 0.0
        self._yaw = 0.0
        self._yaw_offset: float | None = None
        self._vx = 0.0
        self._wz = 0.0
        self._voltage = 0.0
        self._last_rx_time = 0.0
        self._has_new_status = False

        self._odom_pub = self.create_publisher(Odometry, 'odom', 10)
        self._battery_pub = self.create_publisher(Float32, 'battery_voltage', 10)
        self._tf_broadcaster = TransformBroadcaster(self) if self._publish_tf else None
        self.create_subscription(Twist, 'cmd_vel', self._on_cmd_vel, 10)

        self._comm = RobotSerialComm(
            port=port,
            baudrate=baudrate,
            on_status_received=self._on_status_received,
        )
        self._comm.open()
        self.get_logger().info(f'Connected to STM32 on {port} @ {baudrate}')

        self.create_timer(1.0 / tx_rate_hz, self._on_timer)

    def _on_cmd_vel(self, msg: Twist) -> None:
        self._target_vx = float(msg.linear.x)
        self._target_wz = float(msg.angular.z)
        self._last_cmd_time = time.monotonic()

    def _on_status_received(self, status: RobotStatus) -> None:
        now = time.monotonic()
        with self._state_lock:
            vx = 0.5 * (status.vl + status.vr)

            if self._last_rx_time > 0.0:
                dt = now - self._last_rx_time
                if 0.0 < dt < 0.5:
                    if self._use_imu_yaw:
                        if self._yaw_offset is None:
                            self._yaw_offset = status.yaw
                        rel_yaw = normalize_angle(status.yaw - self._yaw_offset)
                        dyaw = normalize_angle(rel_yaw - self._yaw)
                        mid_yaw = self._yaw + 0.5 * dyaw
                        self._yaw = rel_yaw
                        wz = status.wz
                    else:
                        wz = (status.vr - status.vl) / self._wheel_separation
                        mid_yaw = self._yaw + 0.5 * wz * dt
                        self._yaw = normalize_angle(self._yaw + wz * dt)

                    self._x += vx * math.cos(mid_yaw) * dt
                    self._y += vx * math.sin(mid_yaw) * dt
                    self._wz = wz
            elif self._use_imu_yaw:
                self._yaw_offset = status.yaw
                self._yaw = 0.0
                self._wz = status.wz

            self._vx = vx
            self._voltage = status.voltage
            self._last_rx_time = now
            self._has_new_status = True

    def _on_timer(self) -> None:
        # STM32 firmware does not implement link-loss timeout; enforce stop on host.
        if time.monotonic() - self._last_cmd_time > self._cmd_timeout:
            self._comm.send_velocity(0.0, 0.0)
        else:
            self._comm.send_velocity(self._target_vx, self._target_wz)

        with self._state_lock:
            if not self._has_new_status:
                return
            x, y, yaw = self._x, self._y, self._yaw
            vx, wz, voltage = self._vx, self._wz, self._voltage
            self._has_new_status = False

        stamp = self.get_clock().now().to_msg()
        qz = math.sin(0.5 * yaw)
        qw = math.cos(0.5 * yaw)

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = self._odom_frame
        odom.child_frame_id = self._base_frame
        odom.pose.pose.position.x = x
        odom.pose.pose.position.y = y
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw
        odom.pose.covariance[0] = 0.02
        odom.pose.covariance[7] = 0.02
        odom.pose.covariance[35] = 0.01
        odom.twist.twist.linear.x = vx
        odom.twist.twist.angular.z = wz
        odom.twist.covariance[0] = 0.02
        odom.twist.covariance[35] = 0.01
        self._odom_pub.publish(odom)

        if self._tf_broadcaster is not None:
            tf_msg = TransformStamped()
            tf_msg.header.stamp = stamp
            tf_msg.header.frame_id = self._odom_frame
            tf_msg.child_frame_id = self._base_frame
            tf_msg.transform.translation.x = x
            tf_msg.transform.translation.y = y
            tf_msg.transform.rotation.z = qz
            tf_msg.transform.rotation.w = qw
            self._tf_broadcaster.sendTransform(tf_msg)

        # Protocol defines 0.0 V as no valid ADC sample yet.
        if voltage > 0.0:
            self._battery_pub.publish(Float32(data=voltage))

    def destroy_node(self) -> bool:
        self._comm.send_velocity(0.0, 0.0)
        self._comm.close()
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = BaseDriverNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
