"""8FT-test feedback and CMD=2 codecs, recovered from HeadTool_v2 bytecode.

No hardware writes. Parameter responses do not echo the requested channel.
Only one request may be outstanding; discard the session on timeout before retry.
"""
from dataclasses import dataclass
import math
import struct

from .board_protocol import Frame, STATUS_CMD, STATUS_PAYLOAD_SIZE, _encode_host_frame

SUBCOMMAND_CMD = 2
SUB_MODE = 1
SUB_GET_PARAMS = 3
SUB_GET_CALI_FLAG = 6
_SERVO = struct.Struct('<HhhhI')
_IMU = struct.Struct('<I10f')


@dataclass(frozen=True)
class ServoFeedback:
    position_deg: float
    velocity_deg_s: float
    load: float  # firmware units, not measured torque in Nm
    temperature: int
    error: int


@dataclass(frozen=True)
class BoardStatus:
    frame_id: int
    ready_raw: int
    servos: tuple[ServoFeedback, ...]
    device_time_us: int
    imu: tuple[float, ...]  # Pitch, Roll, Yaw, seven uninterpreted values

    @property
    def ready(self):
        return self.ready_raw == 1

    @property
    def error_free(self):
        return all(s.error == 0 for s in self.servos)

    @property
    def positions_deg(self):
        return tuple(s.position_deg for s in self.servos)

    @property
    def imu_pose_available(self):
        return all(math.isfinite(v) for v in self.imu) and any(self.imu)


def decode_status(frame: Frame) -> BoardStatus:
    if frame.cmd != STATUS_CMD or len(frame.payload) != STATUS_PAYLOAD_SIZE:
        raise ValueError('expected CMD=1 with 141-byte payload')
    p = frame.payload
    servos = tuple(ServoFeedback(pos / 100.0, vel / 100.0, load / 100.0, temp, err)
                   for pos, vel, load, temp, err in
                   (_SERVO.unpack_from(p, 1 + i * _SERVO.size) for i in range(8)))
    timestamp, *imu = _IMU.unpack_from(p, 97)
    return BoardStatus(frame.frame_id, p[0], servos, timestamp, tuple(imu))


@dataclass(frozen=True)
class ServoParameters:
    channel: int
    zero: float
    maximum: float
    minimum: float
    vmax: float
    acc: float
    dec: float

    @property
    def range_valid(self):
        return (all(math.isfinite(v) for v in (self.zero, self.minimum, self.maximum,
                                               self.vmax, self.acc, self.dec))
                and 0 <= self.minimum < self.maximum <= 360
                and self.minimum <= self.zero <= self.maximum)


def _channel(channel):
    if type(channel) is not int or not 1 <= channel <= 8:
        raise ValueError('channel must be 1 through 8')
    return channel


def encode_parameter_query(frame_id, channel):
    return _encode_host_frame(frame_id, SUBCOMMAND_CMD, bytes([SUB_GET_PARAMS, _channel(channel)]))


def encode_flag_query(frame_id):
    return _encode_host_frame(frame_id, SUBCOMMAND_CMD, bytes([SUB_GET_CALI_FLAG]))


def encode_mode_request(frame_id, enabled):
    """Prepare bytes only. Never clear calibration flags or send automatically."""
    if type(enabled) is not bool:
        raise ValueError('enabled must be bool')
    return _encode_host_frame(frame_id, SUBCOMMAND_CMD, bytes([SUB_MODE, int(enabled)]))


def _reply_data(frame, sub, size):
    if frame.cmd != SUBCOMMAND_CMD or len(frame.payload) < 2 or frame.payload[0] != sub:
        raise ValueError('unexpected subcommand reply')
    if frame.payload[1] != 1:
        raise ValueError(f'board rejected subcommand {sub}: result {frame.payload[1]}')
    if len(frame.payload) != size + 2:
        raise ValueError('unexpected subcommand reply length')
    return frame.payload[2:]


def decode_parameter_reply(frame, requested_channel):
    """Caller must associate the reply with the single pending query, not frame ID."""
    channel = _channel(requested_channel)
    values = struct.unpack('<6f', _reply_data(frame, SUB_GET_PARAMS, 24))
    return ServoParameters(channel, *values)


def decode_flag_reply(frame):
    flag = _reply_data(frame, SUB_GET_CALI_FLAG, 1)[0]
    if flag not in (0, 1):
        raise ValueError('unexpected calibration flag')
    return bool(flag)


def decode_mode_ack(frame):
    """Confirms request succeeded; actual requested mode belongs to caller state."""
    _reply_data(frame, SUB_MODE, 0)
    return True
