import struct
import unittest
from RaspberryPi.controller.servo_adapter import Axis, Mapping
from RaspberryPi.controller.serial_servo_controller import SerialServoController


class ControllerTests(unittest.TestCase):
    def setUp(self):
        self.ctrl = SerialServoController([Mapping(i+1,90,1,1) for i in range(8)],
            limits=[Axis(180,100,260)]*8,kp=[32]*8,kd=[16]*8,speed=2)
        self.ctrl.start()

    def test_wire_and_sync(self):
        self.ctrl.put([110,100,90,90,90,90,90,90])
        pos, frame = self.ctrl.tick()
        self.assertAlmostEqual(pos[0],180.04)
        self.assertAlmostEqual(pos[1],180.02)
        self.assertEqual(len(frame),41)
        self.assertEqual(frame[3:6],b'\x00\x21\x01')
        self.assertEqual(struct.unpack_from('<HBB',frame,6),(18004,32,16))

    def test_latest_target(self):
        self.ctrl.put([110]*8)
        self.ctrl.put([70]*8)
        pos,_ = self.ctrl.tick()
        self.assertTrue(all(v < 180 for v in pos))

    def test_invalid_atomic(self):
        self.ctrl.put([100]*8)
        with self.assertRaises(ValueError):
            self.ctrl.put({0:0,1:100})
        pos,_ = self.ctrl.tick()
        self.assertTrue(all(v > 180 for v in pos))

    def test_partial_legacy(self):
        target = self.ctrl.put([[2,100]])
        self.assertEqual(target[2],190)
        self.assertEqual(target[0],180)

    def test_stop_blocks_ticks(self):
        self.ctrl.stop()
        with self.assertRaises(RuntimeError):
            self.ctrl.tick()
        with self.assertRaises(RuntimeError):
            self.ctrl.put([90]*8)

    def test_no_serial_transport(self):
        self.assertFalse(hasattr(self.ctrl,'transport'))

    def test_dt_bound(self):
        with self.assertRaises(ValueError):
            self.ctrl.tick(.2)

    def test_invalid_gain(self):
        with self.assertRaises(ValueError):
            SerialServoController([Mapping(i+1,90,1,1) for i in range(8)],kp=[255]*8,kd=[32]*8)
