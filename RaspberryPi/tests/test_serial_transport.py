import struct
import unittest
from RaspberryPi.controller.board_protocol import ServoCommand, crc16_modbus
from RaspberryPi.controller.serial_transport import SerialTransport


def reply(cmd=1, payload=bytes(141)):
    body = struct.pack('<HBB', 7, cmd, len(payload)) + payload
    return b'\x55' + body + struct.pack('<H', crc16_modbus(body)) + b'\xaa'


class FakeSerial:
    def __init__(self, **kwargs):
        self.options = kwargs
        self.is_open = True
        self.buffer = bytearray()
        self.fail = False
        self.writes = []

    @property
    def in_waiting(self):
        return len(self.buffer)

    def read(self, size):
        if self.fail:
            raise OSError('disconnect')
        data = bytes(self.buffer[:size])
        del self.buffer[:size]
        return data

    def write(self, data):
        self.writes.append(data)
        raise AssertionError('read-only transport must never write')

    def close(self):
        self.is_open = False


class TransportTests(unittest.TestCase):
    def setUp(self):
        self.now = 1.0
        self.transport = SerialTransport(serial_factory=self.factory, clock=lambda: self.now)
        self.transport.connect()
        self.addCleanup(self.transport.close)

    def factory(self, **kwargs):
        self.device = FakeSerial(**kwargs)
        return self.device

    def test_settings_and_no_write(self):
        self.assertEqual(self.device.options['baudrate'], 115200)
        self.assertEqual(self.device.options['bytesize'], 8)
        self.assertEqual(self.device.writes, [])
        self.assertEqual(self.transport.poll(), [])

    def test_fragment_and_freshness(self):
        raw = reply()
        self.device.buffer.extend(raw[:50])
        self.assertEqual(self.transport.poll(), [])
        self.device.buffer.extend(raw[50:])
        self.assertEqual(len(self.transport.poll()), 1)
        self.assertTrue(self.transport.status_frame_fresh())
        self.now += 0.6
        self.assertFalse(self.transport.status_frame_fresh())

    def test_non_status_not_fresh(self):
        self.device.buffer.extend(reply(2, b'\x01'))
        self.assertEqual(len(self.transport.poll()), 1)
        self.assertFalse(self.transport.status_frame_fresh())

    def test_prepare_tx_no_write(self):
        commands = [ServoCommand(19300, 32, 32)] * 8
        first = self.transport.prepare_motion(commands)
        second = self.transport.prepare_motion(commands)
        self.assertEqual(len(first), 41)
        self.assertEqual(first[1:3], b'\x00\x00')
        self.assertEqual(second[1:3], b'\x01\x00')
        self.assertEqual(self.device.writes, [])

    def test_read_error_invalidates_connection(self):
        self.device.buffer.extend(reply())
        self.transport.poll()
        self.device.fail = True
        with self.assertRaises(OSError):
            self.transport.poll()
        self.assertFalse(self.transport.connected)
        self.assertIsNone(self.transport.last_status)

    def test_reconnect_resets_partial_frame(self):
        self.device.buffer.extend(reply()[:50])
        self.transport.poll()
        self.transport.close()
        self.transport.connect()
        self.device.buffer.extend(reply())
        self.assertEqual(len(self.transport.poll()), 1)
        self.assertEqual(self.transport.rx_count, 1)


if __name__ == '__main__':
    unittest.main()
