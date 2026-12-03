"""Board transport and offline TX preparation.

CMD=1 decoding is provided by board_feedback. LiveMotion owns explicit mode and motion writes; callers must enforce safety.
Call from one owner thread; connect explicitly, never on import.
"""
from dataclasses import dataclass
import time

from .board_protocol import ReplyParser, Frame, STATUS_CMD, encode_motion
from .board_feedback import decode_status, encode_parameter_query, encode_flag_query, encode_mode_request


@dataclass(frozen=True)
class ReceivedFrame:
    frame: Frame
    received_at: float  # monotonic host clock; not device time


class SerialTransport:
    def __init__(self, port='/dev/ttyACM0', baudrate=115200, *,
                 timeout=0.02, serial_factory=None, clock=time.monotonic):
        if timeout <= 0 or timeout > 0.1:
            raise ValueError('timeout must be in (0, 0.1] seconds')
        self.status_listener = None
        self.port = port
        self.baudrate = baudrate
        self.timeout = timeout
        self._factory = serial_factory
        self._clock = clock
        self._serial = None
        self._parser = ReplyParser()
        self.last_status = None
        self.board_status = None
        self.rx_count = 0
        self._next_id = 0

    @property
    def connected(self):
        return self._serial is not None and self._serial.is_open

    @property
    def rejected_frames(self):
        return self._parser.rejected

    @property
    def out_waiting(self):
        return self._serial.out_waiting

    def connect(self):
        if self.connected:
            raise RuntimeError('already connected')
        self.close()
        factory = self._factory
        if factory is None:
            import serial
            factory = serial.Serial
        # No motion frame is sent. exclusive prevents other cooperating Linux
        # pyserial clients from opening the same port concurrently.
        self._serial = factory(port=self.port, baudrate=self.baudrate,
                               bytesize=8, parity='N', stopbits=1,
                               timeout=self.timeout, write_timeout=self.timeout,
                               xonxoff=False, rtscts=False, dsrdtr=False,
                               exclusive=True)

    def close(self):
        device, self._serial = self._serial, None
        self._parser.reset()
        self.last_status = None
        self.board_status = None
        self.rx_count = 0
        self._next_id = 0
        if device is not None:
            device.close()

    def poll(self, *, wait=True):
        """Read at most 4096 bytes and return CRC-valid frames and update decoded board_status."""
        if not self.connected:
            raise RuntimeError('serial port not connected')
        try:
            available = self._serial.in_waiting
            if not wait and not available:
                return []
            size = min(4096, max(1, available))
            data = self._serial.read(size)
        except Exception:
            self.close()
            raise
        out = []
        for frame in self._parser.feed(data):
            item = ReceivedFrame(frame, self._clock())
            self.rx_count += 1
            if frame.cmd == STATUS_CMD:
                self.last_status = item
                self.board_status = decode_status(frame)
                if self.status_listener is not None:
                    self.status_listener(item.received_at, self.board_status)
            out.append(item)
        return out

    def status_frame_fresh(self, max_age=0.5):
        """Frame freshness only; does not establish device readiness or motion safety."""
        if not self.connected or self.last_status is None:
            return False
        age = self._clock() - self.last_status.received_at
        return 0 <= age <= max_age

    def send_read_query(self, *, channel=None):
        """Send only CMD=2 parameter/flag reads. Session owns reply matching."""
        if not self.connected:
            raise RuntimeError('serial port not connected')
        frame_id = self._next_id
        data = (encode_flag_query(frame_id) if channel is None
                else encode_parameter_query(frame_id, channel))
        self._next_id = (frame_id + 1) & 0xffff
        try:
            if self._serial.write(data) != len(data):
                raise OSError('short serial write')
        except Exception:
            self.close()
            raise
        return frame_id

    def _write_frame(self, data):
        if not self.connected:
            raise RuntimeError('serial port not connected')
        try:
            if self._serial.write(data) != len(data):
                raise OSError('short serial write')
        except Exception:
            self.close()
            raise

    def send_mode_request(self, enabled):
        """Low-level explicit mode request; LiveMotion waits for acknowledgement."""
        data = encode_mode_request(self._next_id, enabled)
        self._next_id = (self._next_id + 1) & 0xffff
        self._write_frame(data)

    def send_motion(self, commands):
        """Low-level wire operation. Use LiveMotion for feedback supervision."""
        self._write_frame(self.prepare_motion(commands))

    def prepare_motion(self, commands):
        """Build bytes for offline inspection; never writes to serial."""
        data = encode_motion(self._next_id, commands)
        self._next_id = (self._next_id + 1) & 0xffff
        return data

    def __enter__(self):
        self.connect()
        return self

    def __exit__(self, exc_type, exc, tb):
        self.close()
