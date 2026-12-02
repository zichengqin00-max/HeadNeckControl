"""Read-only board transport and offline TX preparation.

CMD=1 decoding is provided by board_feedback. Only explicit read-only parameter queries may write; no motion or mode changes.
Call from one owner thread; connect explicitly, never on import.
"""
from dataclasses import dataclass
import time

from .board_protocol import ReplyParser, Frame, STATUS_CMD, encode_motion
from .board_feedback import decode_status, encode_parameter_query, encode_flag_query


@dataclass(frozen=True)
class ReceivedFrame:
    frame: Frame
    received_at: float  # monotonic host clock; not device time


class SerialTransport:
    def __init__(self, port='/dev/ttyACM0', baudrate=115200, *,
                 timeout=0.02, serial_factory=None, clock=time.monotonic):
        if timeout <= 0 or timeout > 0.1:
            raise ValueError('timeout must be in (0, 0.1] seconds')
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

    def poll(self):
        """Read at most 4096 bytes and return CRC-valid frames and update decoded board_status."""
        if not self.connected:
            raise RuntimeError('serial port not connected')
        try:
            size = min(4096, max(1, self._serial.in_waiting))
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
