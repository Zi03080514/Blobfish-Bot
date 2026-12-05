from dataclasses import dataclass
import math
import struct
import threading
import time
from typing import Callable, List, Optional

import serial

FRAME_HEADER = bytes([0xAA, 0x55])
FRAME_TAIL = 0x0D
DIR_DOWNLINK = 0x01
DIR_UPLINK = 0x02
DOWNLINK_LEN = 13
UPLINK_LEN = 22
UPLINK_PREFIX = FRAME_HEADER + bytes([DIR_UPLINK])


@dataclass
class RobotStatus:
    vl: float
    vr: float
    yaw: float
    wz: float
    voltage: float


class RobotProtocol:
    @staticmethod
    def calc_sum8(data: bytes) -> int:
        return sum(data) & 0xFF

    @classmethod
    def encode_downlink(cls, vx: float, wz: float) -> bytes:
        payload = bytearray(FRAME_HEADER)
        payload.append(DIR_DOWNLINK)
        payload.extend(struct.pack('<ff', float(vx), float(wz)))
        payload.append(cls.calc_sum8(payload))
        payload.append(FRAME_TAIL)
        return bytes(payload)

    @classmethod
    def decode_uplink(cls, frame: bytes) -> Optional[RobotStatus]:
        if len(frame) != UPLINK_LEN:
            return None
        if frame[0:3] != UPLINK_PREFIX or frame[21] != FRAME_TAIL:
            return None
        if cls.calc_sum8(frame[0:20]) != frame[20]:
            return None

        vl, vr, yaw, wz, volt_raw = struct.unpack('<ffffB', frame[3:20])
        if not all(math.isfinite(v) for v in (vl, vr, yaw, wz)):
            return None

        return RobotStatus(vl=vl, vr=vr, yaw=yaw, wz=wz, voltage=volt_raw / 10.0)

    @classmethod
    def parse_stream(cls, buffer: bytearray) -> List[RobotStatus]:
        results: List[RobotStatus] = []
        while len(buffer) >= UPLINK_LEN:
            idx = buffer.find(UPLINK_PREFIX)
            if idx == -1:
                # Retain trailing partial header bytes across chunk boundaries.
                if buffer.endswith(FRAME_HEADER):
                    del buffer[:-2]
                elif buffer.endswith(FRAME_HEADER[:1]):
                    del buffer[:-1]
                else:
                    buffer.clear()
                break

            if idx > 0:
                del buffer[:idx]

            if len(buffer) < UPLINK_LEN:
                break

            candidate = bytes(buffer[:UPLINK_LEN])
            status = cls.decode_uplink(candidate)
            if status is not None:
                results.append(status)
                del buffer[:UPLINK_LEN]
            else:
                del buffer[:1]

        return results


class RobotSerialComm:
    def __init__(
        self,
        port: str = '/dev/ttyAMA0',
        baudrate: int = 115200,
        on_status_received: Optional[Callable[[RobotStatus], None]] = None,
    ):
        self.port = port
        self.baudrate = baudrate
        self.on_status_received = on_status_received
        self._serial: Optional[serial.Serial] = None
        self._running = False
        self._thread: Optional[threading.Thread] = None
        self._lock = threading.Lock()

    def open(self) -> None:
        with self._lock:
            if self._serial and self._serial.is_open:
                return
            self._serial = serial.Serial(self.port, self.baudrate, timeout=0.1)
            self._running = True
            self._thread = threading.Thread(target=self._rx_loop, daemon=True)
            self._thread.start()

    def close(self) -> None:
        self._running = False
        if self._thread and self._thread.is_alive():
            self._thread.join(timeout=0.3)
        with self._lock:
            if self._serial and self._serial.is_open:
                self._serial.close()
            self._serial = None

    def send_velocity(self, vx: float, wz: float) -> bool:
        frame = RobotProtocol.encode_downlink(vx, wz)
        with self._lock:
            if self._serial and self._serial.is_open:
                self._serial.write(frame)
                return True
        return False

    def _rx_loop(self) -> None:
        rx_buffer = bytearray()
        while self._running:
            ser = self._serial
            if ser is None or not ser.is_open:
                break
            try:
                data = ser.read(ser.in_waiting or 1)
                if not data:
                    continue
                rx_buffer.extend(data)
                for status in RobotProtocol.parse_stream(rx_buffer):
                    if self.on_status_received:
                        self.on_status_received(status)
            except serial.SerialException:
                if self._running:
                    time.sleep(0.05)
