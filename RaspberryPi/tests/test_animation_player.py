import unittest
from RaspberryPi.controller.animation_player import scaled_frames, plan_targets, play
from RaspberryPi.controller.live_motion import LiveMotion
from RaspberryPi.controller.serial_transport import SerialTransport
from RaspberryPi.controller.servo_adapter import Mapping, load_local_limits
from RaspberryPi.tests.test_live_motion import FakeBoard, Mapper


class AnimationTests(unittest.TestCase):
    def setUp(self):
        self.now = 1.
        self.board = FakeBoard()
        self.mapping = [Mapping(i+1,90,1,1) for i in range(8)]
        self.profile = dict(mapping_and_workspace_confirmed=True,speed_deg_s=2,
                            feedback_timeout_s=.5,tracking_error_deg=1,max_abs_load=2,
                            max_temperature=40,max_neutral_offset_deg=3,
                            xyz_bounds_deg=[[-2,2]]*3,kp=[32]*8,kd=[16]*8)
        self.mapper = Mapper()
        self.live = LiveMotion(SerialTransport(serial_factory=lambda **kw:self.board,
                               clock=lambda:self.now), self.mapping, self.profile,
                               clock=lambda:self.now)
        self.addCleanup(self.live.close)

    def sleep(self, seconds):
        self.now += seconds

    def test_scale_and_limit(self):
        self.assertEqual(scaled_frames([(2,0,-1),(0,0,0)],.5,1),((1,0,-.5),))
        for bad in [0,1.1,float('nan')]:
            with self.assertRaises(ValueError): scaled_frames([(0,0,0)],bad)
        with self.assertRaises(ValueError): scaled_frames([])

    def test_invalid_selected_frame_rejected_before_serial(self):
        with self.assertRaisesRegex(ValueError,'animation frame 2'):
            plan_targets([(0,0,0),(3,0,0)],self.mapper,self.mapping,load_local_limits(),self.profile)
        self.assertFalse(self.live.transport.connected)
        self.assertFalse(self.board.moves)

    def test_finite_animation_with_rate_limit(self):
        self.live.initialize(); self.live.arm()
        reports=[]
        n=play(self.live,self.mapper,[(1,0,0),(-1,0,0),(0,0,0)],clock=lambda:self.now,
               sleep=self.sleep,progress=lambda i,n,s:reports.append(i))
        self.assertEqual(n,3)
        self.assertEqual(reports,[1,2,3])
        self.assertGreaterEqual(len(self.board.moves),75)
        self.assertAlmostEqual(self.board.pos[0],193.,places=2)
        self.assertTrue(all(len(d)==41 for d in self.board.moves))

    def test_fault_aborts_playback(self):
        self.live.initialize(); self.live.arm()
        self.board.err=1
        with self.assertRaises(RuntimeError):
            play(self.live,self.mapper,[(1,0,0)],clock=lambda:self.now,sleep=self.sleep)
        self.assertFalse(self.board.moves)
        self.assertFalse(self.live.armed)

if __name__=='__main__': unittest.main()
