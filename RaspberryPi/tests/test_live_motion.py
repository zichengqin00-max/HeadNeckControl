import struct
import unittest
from RaspberryPi.controller.board_protocol import crc16_modbus
from RaspberryPi.controller.serial_transport import SerialTransport
from RaspberryPi.controller.servo_adapter import Mapping, load_local_limits
from RaspberryPi.controller.live_motion import LiveMotion


def reply(cmd,payload):
    body=struct.pack('<HBB',0,cmd,len(payload))+payload
    return b'\x55'+body+struct.pack('<H',crc16_modbus(body))+b'\xaa'


class FakeBoard:
    def __init__(self):
        self.is_open=True
        self.buffer=b''
        self.writes=[]
        self.axes=load_local_limits()
        self.pos=[a.zero+.5 for a in self.axes]
        self.err=0
        self.load=0
        self.ready=1
        self.timestamp=0
        self.streaming=True
        self.reject_mode=False
        self.short_motion=False

    def status(self):
        self.timestamp+=20000
        return reply(1,bytes([self.ready])+b''.join(struct.pack('<HhhhI',round(v*100),0,self.load,25,self.err) for v in self.pos)+struct.pack('<I10f',self.timestamp,*([0.]*10)))

    @property
    def in_waiting(self):
        if self.streaming and not self.buffer:
            self.buffer=self.status()
        return len(self.buffer)

    def read(self,n):
        data,self.buffer=self.buffer[:n],self.buffer[n:]
        return data

    def write(self,data):
        self.writes.append(data)
        cmd,payload=data[3],data[5:-3]
        if cmd==2:
            if payload[0]==3:
                a=self.axes[payload[1]-1]
                self.buffer+=reply(2,b'\x03\x01'+struct.pack('<6f',a.zero,a.maximum,a.minimum,10,1,1))
            elif payload[0]==6:
                self.buffer+=reply(2,b'\x06\x01\x01')
            elif payload[0]==1:
                self.buffer+=reply(2,bytes([1,0 if self.reject_mode else 1]))
        elif cmd==0:
            if self.short_motion:
                return 0
            self.pos=[struct.unpack_from('<HBB',payload,1+i*4)[0]/100 for i in range(8)]
        return len(data)

    def close(self):
        self.is_open=False

    @property
    def moves(self):
        return [d for d in self.writes if d[3]==0]


class Mapper:
    neck_angle_minmax = [-30,30,-30,30,-25,25]
    def map(self,pose):
        return [90+pose[0]]*8


class LiveTests(unittest.TestCase):
    def setUp(self):
        self.now=1.
        self.board=FakeBoard()
        self.transport=SerialTransport(serial_factory=lambda **kw:self.board,clock=lambda:self.now)
        self.mapping=[Mapping(i+1,90,1,1) for i in range(8)]
        self.profile=dict(mapping_and_workspace_confirmed=True,speed_deg_s=2,feedback_timeout_s=.5,
                          tracking_error_deg=1,max_abs_load=2,max_temperature=40,max_neutral_offset_deg=3,
                          xyz_bounds_deg=[[-2,2]]*3,kp=[32]*8,kd=[16]*8)
        self.live=LiveMotion(self.transport,self.mapping,self.profile,clock=lambda:self.now)
        self.addCleanup(self.live.close)

    def arm(self):
        self.live.initialize()
        self.live.arm()

    def move(self):
        self.live.set_pose((1,0,0),Mapper())
        self.now+=.02
        return self.live.tick()

    def test_explicit_arm_no_motion_and_feedback_start(self):
        self.arm()
        self.assertEqual(self.board.moves,[])
        self.assertAlmostEqual(self.live.current[0],193.5)
        self.move()
        self.assertEqual(len(self.board.moves),1)
        self.assertEqual(struct.unpack_from('<HBB',self.board.moves[0],6),(19354,32,16))
        self.live.close(exit_mode=True)
        self.assertEqual(self.board.writes[-1][5:-3],b'\x01\x00')

    def test_unconfirmed_rejected(self):
        self.profile['mapping_and_workspace_confirmed']=False
        with self.assertRaises(ValueError):
            LiveMotion(self.transport,self.mapping,self.profile)
        self.assertFalse(self.transport.connected)

    def test_mode_rejected(self):
        self.live.initialize()
        self.board.reject_mode=True
        with self.assertRaises(ValueError): self.live.arm()
        self.assertFalse(self.transport.connected)
        self.assertFalse(self.board.moves)

    def test_error_blocks_motion(self):
        self.arm()
        self.board.err=1
        with self.assertRaises(RuntimeError): self.move()
        self.assertFalse(self.board.moves)
        self.assertFalse(self.transport.connected)

    def test_stale_feedback_blocks(self):
        self.arm()
        self.board.streaming=False
        self.now+=.6
        with self.assertRaises(RuntimeError): self.move()
        self.assertFalse(self.board.moves)

    def test_load_blocks(self):
        self.arm()
        self.board.load=300
        with self.assertRaises(RuntimeError): self.move()
        self.assertFalse(self.board.moves)

    def test_outside_pose_fault(self):
        self.arm()
        with self.assertRaises(ValueError): self.live.set_pose((4,0,0),Mapper())
        self.assertFalse(self.board.moves)
        self.assertFalse(self.live.armed)

    def test_short_write_latches_fault(self):
        self.arm()
        self.board.short_motion=True
        with self.assertRaises(OSError): self.move()
        self.assertFalse(self.live.armed)
        self.assertFalse(self.transport.connected)

    def test_tracking_error_blocks(self):
        self.arm()
        self.board.pos[0]+=1.5
        with self.assertRaises(RuntimeError): self.move()
        self.assertFalse(self.board.moves)
