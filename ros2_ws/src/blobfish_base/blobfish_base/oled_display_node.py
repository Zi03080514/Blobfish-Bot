from dataclasses import dataclass
import fcntl
import os
import socket
import struct
import time

from nav_msgs.msg import Odometry
from PIL import Image, ImageDraw, ImageFont
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, Float32, String

_SIOCGIFADDR = 0x8915
_SKIP_IFACE_PREFIXES = ('lo', 'docker', 'br-', 'veth', 'podman', 'virbr')
_SUCCESS_STATUSES = ('LOCALIZED', 'GOAL REACHED')


@dataclass
class DisplayState:
    net_label: str = 'NO NETWORK'
    voltage: float = 0.0
    last_battery_time: float = 0.0
    low_battery_voltage: float = 10.2
    vx: float = 0.0
    wz: float = 0.0
    last_odom_time: float = 0.0
    obstacle_blocked: bool = False
    last_blocked_time: float = 0.0
    custom_status: str = ''
    last_status_time: float = 0.0


@dataclass
class FontSet:
    title: ImageFont.ImageFont
    status: ImageFont.ImageFont
    small: ImageFont.ImageFont
    tiny: ImageFont.ImageFont


def _read_ipv4(iface: str) -> str | None:
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            packed = fcntl.ioctl(
                sock.fileno(),
                _SIOCGIFADDR,
                struct.pack('256s', iface[:15].encode('utf-8')),
            )
            return socket.inet_ntoa(packed[20:24])
    except OSError:
        return None


def _iface_is_up(iface: str) -> bool:
    state_path = os.path.join('/sys/class/net', iface, 'operstate')
    try:
        with open(state_path, 'r', encoding='utf-8') as f:
            return f.read().strip().lower() != 'down'
    except OSError:
        return True


def get_network_label() -> str:
    try:
        ifaces = sorted(os.listdir('/sys/class/net'))
    except OSError:
        return 'NO NETWORK'

    wired_ip = None
    wifi_ip = None
    other_ip = None

    for iface in ifaces:
        if iface.startswith(_SKIP_IFACE_PREFIXES) or not _iface_is_up(iface):
            continue
        ip = _read_ipv4(iface)
        if not ip:
            continue
        if iface.startswith(('eth', 'en')):
            wired_ip = wired_ip or ip
        elif iface.startswith(('wlan', 'wl')):
            wifi_ip = wifi_ip or ip
        elif not iface.startswith('tailscale'):
            other_ip = other_ip or ip

    if wired_ip:
        return f'ETH {wired_ip}'
    if wifi_ip:
        return f'WIFI {wifi_ip}'
    if other_ip:
        return f'NET {other_ip}'
    return 'NO NETWORK'


def load_fonts() -> FontSet:
    bold_candidates = (
        '/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf',
        '/usr/share/fonts/dejavu-sans-fonts/DejaVuSans-Bold.ttf',
        '/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf',
        '/usr/share/fonts/dejavu-sans-fonts/DejaVuSans.ttf',
    )

    def _pick(paths: tuple[str, ...], size: int) -> ImageFont.ImageFont:
        for path in paths:
            if os.path.exists(path):
                try:
                    return ImageFont.truetype(path, size)
                except OSError:
                    pass
        return ImageFont.load_default()

    return FontSet(
        title=_pick(bold_candidates, 20),
        status=_pick(bold_candidates, 16),
        small=_pick(bold_candidates, 13),
        tiny=_pick(bold_candidates, 12),
    )


def _draw_face_box(
    draw: ImageDraw.ImageDraw,
    x0: int,
    y0: int,
    x1: int,
    y1: int,
    look_x: int = 0,
    blink: bool = False,
    alert: bool = False,
    happy: bool = False,
    sleepy: bool = False,
    moving: bool = False,
) -> None:
    draw.rounded_rectangle((x0, y0, x1, y1), radius=5, outline=120, width=1)
    cx = (x0 + x1) // 2
    cy = (y0 + y1) // 2
    eye_y = cy - 4
    mouth_y = cy + 7
    eye_dx = 14

    if alert:
        for sign, ex in ((-1, cx - eye_dx), (1, cx + eye_dx)):
            if sign < 0:
                draw.line([(ex - 3, eye_y - 3), (ex + 2, eye_y), (ex - 3, eye_y + 3)], fill=255, width=2)
            else:
                draw.line([(ex + 3, eye_y - 3), (ex - 2, eye_y), (ex + 3, eye_y + 3)], fill=255, width=2)
        draw.rounded_rectangle((cx - 6, mouth_y - 2, cx + 6, mouth_y + 2), radius=2, fill=255)
        return

    if happy:
        for ex in (cx - eye_dx, cx + eye_dx):
            if blink:
                draw.line([(ex - 4, eye_y), (ex + 4, eye_y)], fill=255, width=2)
            else:
                draw.ellipse((ex - 3, eye_y - 3, ex + 3, eye_y + 3), fill=255)
        draw.arc((cx - 8, mouth_y - 9, cx + 8, mouth_y + 5), start=10, end=170, fill=255, width=2)
        return

    if sleepy:
        for ex in (cx - eye_dx, cx + eye_dx):
            draw.line([(ex - 4, eye_y), (ex + 4, eye_y)], fill=220, width=2)
        draw.line([(cx - 4, mouth_y), (cx + 4, mouth_y)], fill=200, width=2)
        return

    if blink:
        for ex in (cx - eye_dx + look_x, cx + eye_dx + look_x):
            draw.line([(ex - 4, eye_y), (ex + 4, eye_y)], fill=255, width=2)
    else:
        r = 3
        for ex in (cx - eye_dx + look_x, cx + eye_dx + look_x):
            draw.ellipse((ex - r, eye_y - r, ex + r, eye_y + r), fill=255)

    if moving:
        draw.rounded_rectangle((cx - 6, mouth_y - 2, cx + 6, mouth_y + 2), radius=2, fill=255)
    else:
        draw.line([(cx - 7, mouth_y), (cx + 7, mouth_y)], fill=255, width=2)


def render_splash(
    fonts: FontSet,
    subtitle: str = '',
    width: int = 256,
    height: int = 64,
) -> Image.Image:
    img = Image.new('L', (width, height), 0)
    draw = ImageDraw.Draw(img)

    _draw_face_box(draw, x0=10, y0=12, x1=68, y1=52)

    title_y = 14 if subtitle else 20
    draw.text((78, title_y), 'BLOBFISH BOT', font=fonts.title, fill=255)
    if subtitle:
        draw.text((80, 40), subtitle, font=fonts.small, fill=160)
    return img


def _draw_battery(
    draw: ImageDraw.ImageDraw,
    x: int,
    y: int,
    voltage: float,
    low_voltage: float,
    blink_on: bool,
) -> None:
    bw, bh = 22, 11
    low = voltage > 0.0 and voltage < low_voltage
    outline_col = 255 if (not low or blink_on) else 80
    draw.rectangle((x, y, x + bw, y + bh), outline=outline_col, width=1)
    draw.rectangle((x + bw + 1, y + 3, x + bw + 3, y + bh - 3), fill=outline_col)

    if voltage <= 0.0:
        return
    ratio = max(0.0, min(1.0, (voltage - 10.0) / 2.6))
    bars = int(round(ratio * 4.0))
    fill_col = 255 if not low else (255 if blink_on else 60)
    for idx in range(bars):
        bx = x + 2 + idx * 5
        draw.rectangle((bx, y + 2, bx + 3, y + bh - 2), fill=fill_col)


def render_main_ui(
    state: DisplayState,
    fonts: FontSet,
    now: float,
    width: int = 256,
    height: int = 64,
) -> Image.Image:
    img = Image.new('L', (width, height), 0)
    draw = ImageDraw.Draw(img)

    # Top bar: IP on the left, battery icon + voltage on the right
    batt_fresh = state.last_battery_time > 0.0 and (now - state.last_battery_time) <= 5.0
    voltage = state.voltage if batt_fresh else 0.0

    draw.text((4, 2), state.net_label, font=fonts.small, fill=255)
    volt_str = f'{voltage:.1f}V' if voltage > 0.0 else '--.-V'
    volt_w = draw.textlength(volt_str, font=fonts.small)
    volt_x = int(width - 4 - volt_w)
    draw.text((volt_x, 2), volt_str, font=fonts.small, fill=255)
    blink_on = int(now * 2.0) % 2 == 0
    _draw_battery(
        draw,
        x=volt_x - 30,
        y=4,
        voltage=voltage,
        low_voltage=state.low_battery_voltage,
        blink_on=blink_on,
    )
    draw.line([(0, 20), (width - 1, 20)], fill=100, width=1)

    # Body left: minimalist kaomoji face box
    odom_fresh = state.last_odom_time > 0.0 and (now - state.last_odom_time) <= 2.0
    blocked_active = state.obstacle_blocked and (now - state.last_blocked_time) <= 2.0
    custom_active = bool(state.custom_status) and (now - state.last_status_time) <= 5.0
    success_active = custom_active and state.custom_status.upper() in _SUCCESS_STATUSES
    low_batt = 0.0 < voltage < state.low_battery_voltage
    moving = odom_fresh and (abs(state.vx) > 0.01 or abs(state.wz) > 0.05)

    look_x = 0
    if odom_fresh:
        if state.wz > 0.15:
            look_x = -4
        elif state.wz < -0.15:
            look_x = 4
    blink = (now % 3.6) < 0.16

    _draw_face_box(
        draw,
        x0=4,
        y0=24,
        x1=64,
        y1=61,
        look_x=look_x,
        blink=blink,
        alert=blocked_active,
        happy=success_active and not blocked_active,
        sleepy=low_batt and not blocked_active and not success_active,
        moving=moving,
    )

    # Body right: status banner + live velocity
    rx = 72
    if blocked_active:
        draw.rounded_rectangle((rx, 24, width - 4, 43), radius=3, fill=255)
        draw.text((rx + 8, 25), 'OBSTACLE STOP', font=fonts.status, fill=0)
    elif success_active:
        label = state.custom_status.upper()[:16]
        draw.rounded_rectangle((rx, 24, width - 4, 43), radius=3, fill=255)
        label_w = draw.textlength(label, font=fonts.status)
        label_x = int(rx + (width - 4 - rx - label_w) / 2)
        draw.text((label_x, 25), label, font=fonts.status, fill=0)
    elif custom_active:
        draw.text((rx, 25), state.custom_status[:16], font=fonts.status, fill=255)
    elif low_batt:
        draw.rounded_rectangle((rx, 24, width - 4, 43), radius=3, fill=220)
        draw.text((rx + 14, 25), 'LOW BATTERY', font=fonts.status, fill=0)
    elif odom_fresh:
        label = 'RUNNING' if moving else 'READY'
        draw.text((rx, 25), label, font=fonts.status, fill=255)
    else:
        draw.text((rx, 25), 'STANDBY', font=fonts.status, fill=190)

    if odom_fresh:
        tel = f'V {state.vx:+.2f} m/s  W {state.wz:+.2f} r/s'
        draw.text((rx, 47), tel, font=fonts.tiny, fill=235)
    else:
        draw.text((rx, 47), 'WAITING FOR TASK...', font=fonts.tiny, fill=150)

    return img


class OledDisplayNode(Node):
    def __init__(self) -> None:
        super().__init__('oled_display_node')

        self.declare_parameter('i2c_port', 1)
        self.declare_parameter('i2c_address', 0x3C)
        self.declare_parameter('fps', 8.0)
        self.declare_parameter('splash_seconds', 2.0)
        self.declare_parameter('subtitle', '')
        self.declare_parameter('low_battery_voltage', 10.2)

        i2c_port = int(self.get_parameter('i2c_port').value)
        i2c_address = int(self.get_parameter('i2c_address').value)
        fps = float(self.get_parameter('fps').value)
        self._splash_seconds = float(self.get_parameter('splash_seconds').value)
        self._subtitle = str(self.get_parameter('subtitle').value)
        low_batt = float(self.get_parameter('low_battery_voltage').value)

        try:
            from luma.core.interface.serial import i2c
            from luma.oled.device import ssd1362

            serial = i2c(port=i2c_port, address=i2c_address)
            self._device = ssd1362(serial, width=256, height=64)
        except Exception as exc:
            self.get_logger().error(
                f'Failed to initialize SSD1362 OLED on i2c-{i2c_port} '
                f'0x{i2c_address:02x}: {exc}'
            )
            raise

        self._fonts = load_fonts()
        self._state = DisplayState(
            net_label=get_network_label(),
            low_battery_voltage=low_batt,
        )
        self._start_time = time.monotonic()
        self._last_net_check = self._start_time

        self.create_subscription(Float32, 'battery_voltage', self._on_battery, 10)
        self.create_subscription(Odometry, 'odom', self._on_odom, 10)
        self.create_subscription(Bool, 'obstacle_blocked', self._on_blocked, 10)
        self.create_subscription(String, 'robot_status', self._on_status, 10)

        self.create_timer(1.0 / max(1.0, fps), self._on_timer)
        self.get_logger().info(
            f'SSD1362 OLED initialized on i2c-{i2c_port} (0x{i2c_address:02x})'
        )

    def _on_battery(self, msg: Float32) -> None:
        self._state.voltage = float(msg.data)
        self._state.last_battery_time = time.monotonic()

    def _on_odom(self, msg: Odometry) -> None:
        self._state.vx = float(msg.twist.twist.linear.x)
        self._state.wz = float(msg.twist.twist.angular.z)
        self._state.last_odom_time = time.monotonic()

    def _on_blocked(self, msg: Bool) -> None:
        self._state.obstacle_blocked = bool(msg.data)
        self._state.last_blocked_time = time.monotonic()

    def _on_status(self, msg: String) -> None:
        self._state.custom_status = msg.data.strip()
        self._state.last_status_time = time.monotonic()

    def _on_timer(self) -> None:
        now = time.monotonic()
        if (now - self._last_net_check) >= 2.5:
            self._state.net_label = get_network_label()
            self._last_net_check = now

        if (now - self._start_time) < self._splash_seconds:
            frame = render_splash(self._fonts, subtitle=self._subtitle)
        else:
            frame = render_main_ui(self._state, self._fonts, now)

        if frame.mode != self._device.mode:
            frame = frame.convert(self._device.mode)
        self._device.display(frame)

    def destroy_node(self) -> bool:
        try:
            self._device.clear()
        except Exception:
            pass
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    try:
        node = OledDisplayNode()
    except Exception:
        rclpy.try_shutdown()
        return

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
