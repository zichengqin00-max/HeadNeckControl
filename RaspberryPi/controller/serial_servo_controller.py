"""New eight-servo control backend. This stage is preview-only: no serial writes.
Original input sources can submit old-space angles via put(). All output is
converted to physical degrees before synchronized interpolation and wire encoding.
"""
import math
import json
from pathlib import Path
from threading import Lock
from .servo_adapter import Mapping, build_commands, convert_old_angles, load_local_limits
from .board_protocol import encode_motion


def load_mapping(path):
    data = json.loads(Path(path).read_text(encoding='utf-8'))
    if set(data) != {f'S{i}' for i in range(1, 9)}:
        raise ValueError('mapping must contain S1..S8')
    mapping = tuple(Mapping(**data[f'S{i}']) for i in range(1, 9))
    if {m.source_channel for m in mapping} != set(range(1, 9)):
        raise ValueError('mapping channels must be a permutation')
    return mapping


class SerialServoController:
    """Latest-target, deterministic synchronized preview. Single tick owner.

    No serial object or hardware operation is exposed by this class. Preview
    mappings are hypothetical until verified on the actual tendon mechanism.
    """
    def __init__(self, mapping, *, limits=None, kp, kd, speed=2.0):
        self.mapping = tuple(mapping)
        self.limits = tuple(load_local_limits() if limits is None else limits)
        self.kp, self.kd = tuple(kp), tuple(kd)
        if not math.isfinite(speed) or not 0 < speed <= 100:
            raise ValueError('speed must be within (0, 100] degrees/s')
        self.speed = float(speed)
        self.current = tuple(a.zero for a in self.limits)
        build_commands(self.current, self.limits, self.kp, self.kd)
        if len(self.mapping) != 8 or {m.source_channel for m in self.mapping} != set(range(1, 9)):
            raise ValueError('eight unique source channels required')
        self._logical = tuple(next(m.old_zero for m in self.mapping if m.source_channel == i)
                              for i in range(1, 9))
        self._target = self.current
        self._lock = Lock()
        self.running = False
        self._frame_id = 0

    def start(self):
        with self._lock:
            self.running = True

    def stop(self):
        with self._lock:
            self.running = False
            self._target = self.current

    def get_servo_count(self):
        return 8

    def put(self, task):
        """Legacy full vector or indexed updates, always in original angle space."""
        with self._lock:
            if not self.running:
                raise RuntimeError('controller not started')
            if isinstance(task, dict):
                pairs = tuple(task.items())
            elif isinstance(task, (list, tuple)) and len(task) == 8 and all(isinstance(v, (float, int)) for v in task):
                pairs = tuple(enumerate(task))
            elif isinstance(task, (list, tuple)) and task and all(isinstance(v, (list, tuple)) and len(v) == 2 for v in task):
                pairs = tuple(task)
            else:
                raise ValueError('expected eight angles or indexed updates')
            proposed = list(self._logical)
            seen = set()
            for index, value in pairs:
                if type(index) is not int or not 0 <= index < 8 or index in seen:
                    raise ValueError('invalid or duplicate channel index')
                if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
                    raise ValueError('invalid angle')
                seen.add(index)
                proposed[index] = float(value)
            target = convert_old_angles(proposed, self.mapping, self.limits)
            build_commands(target, self.limits, self.kp, self.kd)
            self._logical, self._target = tuple(proposed), target
            return target

    def set_angles(self, angles):
        return self.put(angles)

    def set_angle(self, channel_index, angle):
        return self.put({channel_index: angle})

    def tick(self, dt=0.02):
        """Advance by at most one 20 ms step; return physical position and encoded frame."""
        if not math.isfinite(dt) or not 0 < dt <= 0.02:
            raise ValueError('dt must be in (0, 0.02]')
        with self._lock:
            if not self.running:
                raise RuntimeError('controller not started')
            delta = tuple(b-a for a,b in zip(self.current, self._target))
            span = max(map(abs, delta))
            factor = min(1.0, self.speed * dt / span) if span else 1.0
            current = tuple(a + factor*d for a,d in zip(self.current, delta))
            commands = build_commands(current, self.limits, self.kp, self.kd)
            frame = encode_motion(self._frame_id, commands)
            self.current = current
            self._frame_id = (self._frame_id + 1) & 0xffff
            return current, frame
