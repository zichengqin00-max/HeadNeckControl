import unittest
from RaspberryPi.controller.motion_sources import wave_pose, preflight, validate_pose
from RaspberryPi.controller.servo_adapter import Mapping,load_local_limits
from RaspberryPi.tests.test_live_motion import Mapper

class Trajectories(unittest.TestCase):
    def setUp(self):
        self.mapping=[Mapping(i+1,90,1,1) for i in range(8)]
        self.limits=load_local_limits()
        self.mapper=Mapper()
        self.profile={'xyz_bounds_deg':[[-2,2]]*3,'kp':[32]*8,'kd':[16]*8}
    def test_wave_axes_and_endpoints(self):
        for axis in range(4):
            self.assertTrue(all(abs(v)<1e-9 for v in wave_pose(5,axis,1,5)))
        self.assertEqual(wave_pose(1.25,0,1,5),(1.,0.,0.))
    def test_preflight_full_path(self):
        self.assertEqual(preflight((wave_pose(i/50,3,1,5) for i in range(250)),self.mapper,self.mapping,self.limits,self.profile),250)
    def test_outside_rejected(self):
        with self.assertRaises(ValueError): validate_pose((3,0,0),self.mapper,self.mapping,self.limits,self.profile)
    def test_upstream_clamp_not_accepted(self):
        self.profile['xyz_bounds_deg']=[[-100,100]]*3
        with self.assertRaises(ValueError): validate_pose((31,0,0),self.mapper,self.mapping,self.limits,self.profile)
    def test_empty_rejected(self):
        with self.assertRaises(ValueError): preflight([],self.mapper,self.mapping,self.limits,self.profile)
