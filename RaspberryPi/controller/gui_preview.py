"""GUI offline motion backend: physical-degree preview, never opens a port."""
import math
from .servo_adapter import build_commands, convert_old_angles, load_local_limits
from .board_protocol import encode_motion


class PreviewMotion:
    def __init__(self, mapper, mapping, *, speed=2):
        if not math.isfinite(speed) or not 0 < speed <= 100:
            raise ValueError('invalid preview speed')
        self.mapper, self.mapping, self.speed = mapper, tuple(mapping), speed
        self.limits = load_local_limits()
        self.current = self.target = tuple(a.zero for a in self.limits)
        self.kp = self.kd = (32,) * 8
        self.frame_id = 0

    def set_positions(self, positions, kp, kd):
        positions, kp, kd = tuple(positions), tuple(kp), tuple(kd)
        build_commands(positions, self.limits, kp, kd)
        self.target, self.kp, self.kd = positions, kp, kd

    def set_pose(self, pose, kp, kd):
        if len(pose) != 3 or not all(math.isfinite(v) for v in pose):
            raise ValueError('invalid XYZ pose')
        self.set_positions(convert_old_angles(self.mapper.map(list(pose)), self.mapping, self.limits), kp, kd)

    def stop(self):
        self.target = self.current

    def tick(self, dt=.02):
        if not math.isfinite(dt) or not 0 < dt <= .02:
            raise ValueError('invalid preview step')
        delta = tuple(b-a for a,b in zip(self.current,self.target))
        span = max(map(abs,delta))
        factor = min(1, self.speed*dt/span) if span else 1
        proposed = tuple(a+factor*d for a,d in zip(self.current,delta))
        frame = encode_motion(self.frame_id, build_commands(proposed,self.limits,self.kp,self.kd))
        self.current = proposed
        self.frame_id = (self.frame_id+1) & 65535
        return proposed, frame
