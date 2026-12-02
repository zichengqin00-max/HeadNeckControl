import struct
import unittest
from RaspberryPi.controller.board_protocol import Frame
from RaspberryPi.controller.board_feedback import (
    decode_status, encode_parameter_query, encode_flag_query, encode_mode_request,
    decode_parameter_reply, decode_flag_reply, decode_mode_ack,
)
from test_serial_transport import FakeSerial, reply
from RaspberryPi.controller.serial_transport import SerialTransport


def payload(ready=1, err=0, imu=None):
    return bytes([ready]) + b''.join(struct.pack('<HHHhI', 19300+i, 65536-123,
            65536-456, 29+i, err if i == 7 else 0) for i in range(8)) + struct.pack(
                '<I10f', 123456, *(imu if imu is not None else [0]*10))


class FeedbackTests(unittest.TestCase):
    def test_status_layout(self):
        p = payload(imu=[1., 2., 3.] + [0.]*7)
        self.assertEqual(len(p), 141)
        s = decode_status(Frame(3, 1, p))
        self.assertTrue(s.ready and s.error_free and s.imu_pose_available)
        self.assertEqual(s.servos[0].position_deg, 193.)
        self.assertEqual(s.servos[7].position_deg, 193.07)
        self.assertEqual(s.servos[7].temperature, 36)
        self.assertEqual(s.servos[0].velocity_deg_s, -1.23)
        self.assertEqual(s.servos[0].load, -4.56)
        self.assertEqual(s.device_time_us, 123456)
        self.assertEqual(s.imu[:3], (1., 2., 3.))

    def test_not_ready_and_error(self):
        s = decode_status(Frame(3, 1, payload(2, 0x80000001)))
        self.assertFalse(s.ready or s.error_free or s.imu_pose_available)
        self.assertEqual(s.servos[7].error, 0x80000001)

    def test_bad_status(self):
        for f in (Frame(0, 2, payload()), Frame(0, 1, b'')):
            with self.assertRaises(ValueError):
                decode_status(f)

    def test_request_layout(self):
        self.assertEqual(encode_parameter_query(0, 8)[3:7], b'\x02\x02\x03\x08')
        self.assertEqual(encode_mode_request(0, True)[5:-3], b'\x01\x01')
        self.assertEqual(encode_mode_request(0, False)[5:-3], b'\x01\x00')
        self.assertEqual(encode_flag_query(0)[5:-3], b'\x06')
        with self.assertRaises(ValueError):
            encode_parameter_query(0, 0)

    def test_reply_layout(self):
        f = Frame(0, 2, b'\x03\x01' + struct.pack('<6f', 193, 300, 99, 100, 50, 50))
        p = decode_parameter_reply(f, 1)
        self.assertEqual((p.channel, p.zero, p.maximum, p.minimum), (1, 193., 300., 99.))
        self.assertTrue(p.range_valid)
        self.assertTrue(decode_mode_ack(Frame(0, 2, b'\x01\x01')))
        self.assertFalse(decode_flag_reply(Frame(0, 2, b'\x06\x01\x00')))

    def test_reject_bad_replies(self):
        for f in (Frame(0, 2, b'\x01\x00'), Frame(0, 2, b'\x01\x01\x01'), Frame(0, 1, b'\x01\x01')):
            with self.assertRaises(ValueError):
                decode_mode_ack(f)
        with self.assertRaises(ValueError):
            decode_parameter_reply(Frame(0, 2, b'\x03\x01'), 1)

    def test_transport_decoded_state(self):
        t = SerialTransport(serial_factory=FakeSerial)
        with t:
            t._serial.buffer.extend(reply(payload=payload()))
            t.poll()
            self.assertTrue(t.board_status.ready)
            self.assertEqual(t._serial.writes, [])
        self.assertIsNone(t.board_status)

if __name__ == '__main__':
    unittest.main()
