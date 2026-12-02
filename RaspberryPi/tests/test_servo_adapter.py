import unittest
from RaspberryPi.controller.servo_adapter import (Axis, Mapping, load_local_limits,
    effective_limits, build_commands, convert_old_angles)
from RaspberryPi.controller.board_feedback import ServoParameters


class AdapterTests(unittest.TestCase):
    def setUp(self):
        self.axes = load_local_limits()
        self.zero = tuple(a.zero for a in self.axes)

    def test_neutral_commands(self):
        commands = build_commands(self.zero, self.axes, [32]*8, [32]*8)
        self.assertEqual([c.pos for c in commands], [19300,12700,20300,14000,16500,20000,19000,20000])

    def test_intersection(self):
        params = [ServoParameters(i, 180, 250, 100, 2, 1, 1) for i in range(1,9)]
        self.assertEqual(effective_limits(self.axes, params)[0], Axis(193,100,250))

    def test_conflict(self):
        params = [ServoParameters(i, 100, 120, 80, 2, 1, 1) for i in range(1,9)]
        with self.assertRaises(ValueError):
            effective_limits(self.axes, params)

    def test_bad_position(self):
        with self.assertRaises(ValueError):
            build_commands([0]*8, self.axes, [32]*8, [32]*8)

    def test_explicit_mapping(self):
        mapping = [Mapping(i, 90, -1 if i == 1 else 1, 2) for i in range(1,9)]
        self.assertEqual(convert_old_angles([91]*8, mapping, self.axes)[0],191)
        self.assertEqual(convert_old_angles([90]*8, mapping, self.axes),self.zero)

    def test_bad_mapping(self):
        with self.assertRaises(ValueError):
            convert_old_angles([90]*8, [Mapping(1,90,1,1)]*8,self.axes)
