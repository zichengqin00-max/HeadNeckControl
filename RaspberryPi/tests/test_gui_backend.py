import time
import unittest
from RaspberryPi.controller.gui_preview import PreviewMotion
from RaspberryPi.controller.gui_worker import BoardWorker
from RaspberryPi.controller.servo_adapter import Mapping


class Mapper:
    def map(self, pose):
        return [90+pose[0]]*8


class PreviewTests(unittest.TestCase):
    def setUp(self):
        self.preview=PreviewMotion(Mapper(),[Mapping(i+1,90,1,1) for i in range(8)])

    def test_pose_frame_and_synchronized_step(self):
        p=self.preview
        initial=p.current
        p.set_pose((1,0,0),[32]*8,[33]*8)
        positions,frame=p.tick()
        self.assertEqual(len(frame),41)
        self.assertAlmostEqual(positions[0]-initial[0],.04)
        self.assertEqual(frame[8:10],bytes([32,33]))

    def test_reject_invalid_target_without_mutation(self):
        p=self.preview
        with self.assertRaises(ValueError): p.set_positions([999]*8,[32]*8,[32]*8)
        self.assertEqual(p.target,p.current)

    def test_stop_and_latest_target(self):
        p=self.preview
        p.set_pose((1,0,0),[32]*8,[32]*8)
        p.set_pose((-1,0,0),[32]*8,[32]*8)
        before=p.current
        p.tick(); self.assertLess(p.current[0],before[0])
        p.stop(); before=p.current; p.tick(); self.assertEqual(before,p.current)


class MonitorTransport:
    def __init__(self,*args,**kwargs):
        self.board_status='simulated'; self.closed=False
    def connect(self): pass
    def poll(self): return []
    def status_frame_fresh(self,age): return True
    def close(self): self.closed=True


class WorkerTests(unittest.TestCase):
    def test_read_only_worker(self):
        t=MonitorTransport()
        w=BoardWorker('fake',transport_factory=lambda *a,**k:t)
        w.start()
        try:
            deadline=time.monotonic()+1
            while w.snapshot()[1] is None and time.monotonic()<deadline: time.sleep(.005)
            self.assertEqual(w.snapshot()[:2],('monitoring','simulated'))
            with self.assertRaises(RuntimeError): w.request_arm()
            with self.assertRaises(RuntimeError): w.set_pose((0,0,0))
        finally:
            w.stop(); w.thread.join(1)
        self.assertTrue(t.closed); self.assertEqual(w.snapshot()[0],'stopped')

    def test_connection_error_visible(self):
        def fail(*a,**k): raise OSError('unavailable')
        w=BoardWorker('fake',transport_factory=fail); w.start(); w.thread.join(1)
        self.assertEqual(w.snapshot()[0],'fault'); self.assertIn('unavailable',w.snapshot()[3])
