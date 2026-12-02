"""HeadTool 8FT-test wire format, based on section 14 of the local guide.

No serial I/O or automatic motion. CMD=1 payload field offsets remain unknown.
"""
from dataclasses import dataclass
import struct

SERVO_COUNT = 8
MOTION_CMD = 0
STATUS_CMD = 1
POSITION_MODE = 1
STATUS_PAYLOAD_SIZE = 141


def _uint(value, maximum, name):
    if type(value) is not int or not 0 <= value <= maximum:
        raise ValueError(f"{name} must be an integer in [0, {maximum}]")
    return value


def crc16_modbus(data: bytes) -> int:
    crc = 0xffff
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ (0xa001 if crc & 1 else 0)
    return crc


@dataclass(frozen=True)
class ServoCommand:
    pos: int  # raw 0.01 degree; wire bounds only, not mechanical bounds
    kp: int
    kd: int

    def __post_init__(self):
        _uint(self.pos, 65535, 'pos')
        _uint(self.kp, 254, 'kp')
        _uint(self.kd, 254, 'kd')


@dataclass(frozen=True)
class Frame:
    frame_id: int
    cmd: int
    payload: bytes


def _encode_host_frame(frame_id: int, cmd: int, payload: bytes) -> bytes:
    _uint(frame_id, 65535, 'frame_id')
    _uint(cmd, 255, 'cmd')
    if len(payload) > 255:
        raise ValueError('payload too long')
    body = struct.pack('<HBB', frame_id, cmd, len(payload)) + payload
    return b'\xaa' + body + struct.pack('<H', crc16_modbus(body)) + b'\x55'


def encode_motion(frame_id: int, commands) -> bytes:
    """Encode exactly eight per-servo records; caller enforces motion safety."""
    commands = tuple(commands)
    if len(commands) != SERVO_COUNT or not all(isinstance(c, ServoCommand) for c in commands):
        raise ValueError('eight ServoCommand records required')
    payload = bytes([POSITION_MODE]) + b''.join(
        struct.pack('<HBB', c.pos, c.kp, c.kd) for c in commands
    )
    return _encode_host_frame(frame_id, MOTION_CMD, payload)


class ReplyParser:
    """Incrementally extract CRC-valid reply frames from arbitrary byte chunks.

    Do not interpret raw CMD=1 fields until their offsets are confirmed.
    Reset on reconnect. A valid frame alone never authorizes movement.
    """
    def __init__(self):
        self._buffer = bytearray()
        self.rejected = 0

    def reset(self):
        self._buffer.clear()
        self.rejected = 0

    def feed(self, data: bytes) -> list[Frame]:
        self._buffer.extend(data)
        frames = []
        while self._buffer:
            start = self._buffer.find(b'\x55')
            if start == -1:
                self._buffer.clear()
                break
            del self._buffer[:start]
            if len(self._buffer) < 5:
                break
            frame_id, cmd, length = struct.unpack_from('<HBB', self._buffer, 1)
            if cmd == STATUS_CMD and length != STATUS_PAYLOAD_SIZE:
                self.rejected += 1
                del self._buffer[0]
                continue
            total = length + 8
            if len(self._buffer) < total:
                break
            body = self._buffer[1:5 + length]
            received_crc, = struct.unpack_from('<H', self._buffer, 5 + length)
            if self._buffer[total - 1] != 0xaa or crc16_modbus(body) != received_crc:
                self.rejected += 1
                del self._buffer[0]
                continue
            frames.append(Frame(frame_id, cmd, bytes(body[4:])))
            del self._buffer[:total]
        return frames
