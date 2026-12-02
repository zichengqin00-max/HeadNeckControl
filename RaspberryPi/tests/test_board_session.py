import struct
import unittest
from RaspberryPi.controller.board_protocol import crc16_modbus
from RaspberryPi.controller.serial_transport import SerialTransport
from RaspberryPi.controller.board_session import BoardSession


def reply(payload):
    body = struct.pack('<HBB', 0, 2, len(payload)) + payload
    return b'\x55' + body + struct.pack('<H', crc16_modbus(body)) + b'\xaa'


class Device:
    def __init__(self, **kwargs):
        self.is_open = True
        self.buffer = b''
        self.writes = []
        self.drop = False
        self.ambiguous = False
        self.short = False

    @property
    def in_waiting(self):
        return len(self.buffer)

    def read(self, n):
        data, self.buffer = self.buffer[:n], self.buffer[n:]
        return data

    def write(self, data):
        self.writes.append(data)
        if self.short:
            return 0
        if not self.drop:
            payload = data[5:-3]
            if payload[0] == 3:
                self.buffer += reply(b'\x03\x01' + struct.pack('<6f', 180, 300, 10, 2, 1, 1))
            else:
                self.buffer += reply(b'\x06\x01\x01')
            if self.ambiguous:
                self.buffer += self.buffer
        return len(data)

    def close(self):
        self.is_open = False


class SessionTests(unittest.TestCase):
    def setUp(self):
        self.device = Device()
        self.transport = SerialTransport(serial_factory=lambda **kw: self.device)
        self.transport.connect()
        self.addCleanup(self.transport.close)

    def test_queries_only(self):
        session = BoardSession(self.transport)
        params, flag = session.initialize()
        self.assertEqual([p.channel for p in params], list(range(1, 9)))
        self.assertTrue(flag)
        self.assertEqual([d[5:-3] for d in self.device.writes],
                         [bytes([3, i]) for i in range(1, 9)] + [b'\x06'])
        with self.assertRaises(RuntimeError):
            session.initialize()

    def test_timeout_closes(self):
        self.device.drop = True
        with self.assertRaises(TimeoutError):
            BoardSession(self.transport, timeout=.001).initialize()
        self.assertFalse(self.transport.connected)

    def test_duplicate_closes(self):
        self.device.ambiguous = True
        with self.assertRaises(RuntimeError):
            BoardSession(self.transport).initialize()
        self.assertFalse(self.transport.connected)

    def test_short_write_closes(self):
        self.device.short = True
        with self.assertRaises(OSError):
            BoardSession(self.transport).initialize()
        self.assertFalse(self.transport.connected)
