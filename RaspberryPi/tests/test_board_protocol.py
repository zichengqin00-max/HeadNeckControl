import struct
import unittest
from RaspberryPi.controller.board_protocol import (
    ServoCommand, ReplyParser, Frame, encode_motion, crc16_modbus,
)


def reply(frame_id, cmd, payload):
    body = struct.pack('<HBB', frame_id, cmd, len(payload)) + payload
    return b'\x55' + body + struct.pack('<H', crc16_modbus(body)) + b'\xaa'


class ProtocolTests(unittest.TestCase):
    def test_crc_reference(self):
        self.assertEqual(crc16_modbus(b'123456789'), 0x4b37)

    def test_motion_layout(self):
        commands = [ServoCommand(19300 + i, 32 + i, 40 + i) for i in range(8)]
        frame = encode_motion(0x1234, commands)
        self.assertEqual(len(frame), 41)
        self.assertEqual(frame[:6], bytes.fromhex('aa 34 12 00 21 01'))
        self.assertEqual(frame[6:10], bytes.fromhex('64 4b 20 28'))
        self.assertEqual(struct.unpack('<HBB', frame[34:38]), (19307, 39, 47))
        self.assertEqual(frame[-1], 0x55)
        self.assertEqual(struct.unpack('<H', frame[-3:-1])[0], crc16_modbus(frame[1:-3]))

    def test_invalid_fields(self):
        for values in [(65536, 32, 32), (-1, 32, 32), (1, 255, 0), (1, 0, 255), (1.1, 0, 0)]:
            with self.assertRaises(ValueError):
                ServoCommand(*values)
        with self.assertRaises(ValueError):
            encode_motion(1, [ServoCommand(1, 32, 32)] * 7)
        with self.assertRaises(ValueError):
            encode_motion(65536, [ServoCommand(1, 32, 32)] * 8)

    def test_fragmented_status(self):
        payload = bytes(range(141))
        raw = reply(17, 1, payload)
        self.assertEqual(len(raw), 149)
        parser = ReplyParser()
        frames = []
        for byte in raw:
            frames.extend(parser.feed(bytes([byte])))
        self.assertEqual(frames, [Frame(17, 1, payload)])

    def test_multiple_replies_and_noise(self):
        parser = ReplyParser()
        self.assertEqual(parser.feed(b'noise' + reply(1, 2, b'\x01') + reply(2, 1, bytes(141))),
                         [Frame(1, 2, b'\x01'), Frame(2, 1, bytes(141))])

    def test_bad_crc_recovery(self):
        raw = bytearray(reply(1, 1, bytes(141)))
        raw[-3] ^= 1
        parser = ReplyParser()
        self.assertEqual(parser.feed(raw + reply(2, 1, bytes(141))), [Frame(2, 1, bytes(141))])
        self.assertEqual(parser.rejected, 1)

    def test_wrong_status_length(self):
        parser = ReplyParser()
        self.assertEqual(parser.feed(reply(1, 1, bytes(3)) + reply(2, 1, bytes(141))), [Frame(2, 1, bytes(141))])
        self.assertGreaterEqual(parser.rejected, 1)


if __name__ == '__main__':
    unittest.main()
