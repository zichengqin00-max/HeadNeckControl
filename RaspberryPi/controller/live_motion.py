"""Single-owner live motion session. Explicit opt-in, no calibration writes.
Stops host transmission on faults; NOT a hardware emergency stop.
"""
import json
import math
from pathlib import Path
import time
from .board_session import BoardSession
from .board_feedback import SUBCOMMAND_CMD, decode_mode_ack
from .servo_adapter import Axis, build_commands, convert_old_angles, effective_limits, load_local_limits
from .serial_servo_controller import load_mapping
from .motion_sources import validate_pose


def positive(value, name, maximum=None):
    if (isinstance(value, bool) or not isinstance(value, (int, float)) or
            not math.isfinite(value) or value <= 0 or (maximum is not None and value > maximum)):
        raise ValueError(f'invalid {name}')
    return float(value)


class LiveMotion:
    """Use measured initial positions, bounded coordinated steps, fresh status.

    The provided physical operating envelope and mapping MUST be verified for
    this assembled tendon mechanism. Per-axis bounds cannot certify tension.
    """
    def __init__(self, transport, mapping, profile, *, clock=time.monotonic):
        self.transport, self.mapping, self.clock = transport, tuple(mapping), clock
        if profile.get('mapping_and_workspace_confirmed') is not True:
            raise ValueError('explicitly confirmed mapping and workspace required')
        self.local = load_local_limits()
        self.speed = positive(profile['speed_deg_s'], 'speed', 2)
        self.max_age = positive(profile['feedback_timeout_s'], 'feedback timeout', .5)
        self.max_error = positive(profile['tracking_error_deg'], 'tracking error')
        self.max_load = positive(profile['max_abs_load'], 'load threshold')
        self.max_temp = positive(profile['max_temperature'], 'temperature threshold')
        self.kp, self.kd = tuple(profile['kp']), tuple(profile['kd'])
        self.radius = positive(profile['max_neutral_offset_deg'], 'neutral offset')
        self.pose_bounds = tuple(tuple(pair) for pair in profile['xyz_bounds_deg'])
        self.profile = dict(profile)
        if len(self.pose_bounds) != 3 or any(len(p) != 2 or not all(math.isfinite(v) for v in p) or not p[0] <= 0 <= p[1] or p[0] >= p[1] for p in self.pose_bounds):
            raise ValueError('invalid confirmed XYZ bounds')
        build_commands(tuple(a.zero for a in self.local), self.local, self.kp, self.kd)
        # Validate mapping permutation, directions and zero conversion before connection.
        convert_old_angles(tuple(next(m.old_zero for m in self.mapping if m.source_channel == i) for i in range(1,9)), self.mapping, self.local)
        self.limits = ()
        self.armed = False
        self.current = self.target = None
        self.last_tick = None
        self.last_device_time = None
        self.last_progress_at = None
        self.session = None
        self.mode_confirmed = False
        self.fault = None

    @classmethod
    def from_files(cls, transport, mapping_path, profile_path, **kwargs):
        return cls(transport, load_mapping(mapping_path), json.loads(Path(profile_path).read_text(encoding='utf-8')), **kwargs)

    def _fail(self, exc):
        self.fault = str(exc)
        self.armed = False
        self.mode_confirmed = False
        self.target = None
        self.transport.close()

    def _mode(self, enabled):
        self.transport.send_mode_request(enabled)
        deadline = self.clock() + 1.5
        while self.clock() < deadline:
            replies = [item.frame for item in self.transport.poll() if item.frame.cmd == SUBCOMMAND_CMD]
            if replies:
                if len(replies) != 1 or self.clock() >= deadline:
                    raise RuntimeError('ambiguous or late mode acknowledgement')
                decode_mode_ack(replies[0])
                self.mode_confirmed = enabled
                return
        raise TimeoutError('mode acknowledgement timeout')

    def initialize(self):
        """Read parameters and current flag; does not change mode or move."""
        try:
            self.transport.connect()
            self.session = BoardSession(self.transport, clock=self.clock)
            params, flag = self.session.initialize()
            limits = effective_limits(self.local, params)
            if not flag:
                raise RuntimeError('board calibration flag not set; no calibration writes')
            if any(abs(a.zero-p.zero) > .01 for a,p in zip(limits, params)):
                raise RuntimeError('board zero differs from local calibration')
            if any(not 0 < self.speed <= p.vmax for p in params):
                raise RuntimeError('speed exceeds board vmax or vmax invalid')
            self.limits = tuple(Axis(a.zero, max(a.minimum,a.zero-self.radius), min(a.maximum,a.zero+self.radius)) for a in limits)
            return params, flag
        except Exception as exc:
            self._fail(exc)
            raise

    def _check_status(self, reference=None):
        if not self.transport.status_frame_fresh(self.max_age):
            raise RuntimeError('feedback missing/stale')
        status = self.transport.board_status
        if not status or not status.ready or not status.error_free:
            raise RuntimeError('board not ready or servo fault')
        now = self.clock()
        if self.last_device_time != status.device_time_us:
            self.last_device_time, self.last_progress_at = status.device_time_us, now
        elif self.last_progress_at is None or now-self.last_progress_at > self.max_age:
            raise RuntimeError('device feedback timestamp stalled')
        build_commands(status.positions_deg, self.limits, self.kp, self.kd)
        for i, s in enumerate(status.servos, 1):
            if abs(s.load) > self.max_load or s.temperature > self.max_temp:
                raise RuntimeError(f'S{i}: load or temperature threshold exceeded')
        if reference is not None and max(abs(a-b) for a,b in zip(status.positions_deg, reference)) > self.max_error:
            raise RuntimeError('tracking error exceeded')
        return status

    def arm(self):
        """Explicit caller action after initialize; no movement on arm."""
        if self.armed or self.fault or not self.limits or not self.transport.connected:
            raise RuntimeError('fresh initialized session required')
        try:
            self._mode(True)
            # Require a status received AFTER acknowledgement.
            baseline = self.transport.last_status
            deadline = self.clock()+1.5
            while self.clock() < deadline:
                self.transport.poll()
                if self.transport.last_status is not None and self.transport.last_status is not baseline:
                    break
            else:
                raise TimeoutError('no status after mode acknowledgement')
            status = self._check_status()
            self.current = tuple(status.positions_deg)
            self.target = None
            self.last_tick = self.clock()
            self.armed = True
        except Exception as exc:
            self._fail(exc)
            raise

    def set_pose(self, pose, mapper):
        if not self.armed:
            raise RuntimeError('motion not armed')
        try:
            if len(pose) != 3 or any(not math.isfinite(v) or not a <= v <= b for v,(a,b) in zip(pose,self.pose_bounds)):
                raise ValueError('pose outside confirmed workspace')
            self.target = validate_pose(pose, mapper, self.mapping, self.limits, self.profile)
        except Exception as exc:
            self._fail(exc)
            raise
        return self.target

    def tick(self):
        if not self.armed:
            raise RuntimeError('motion not armed')
        try:
            if any(item.frame.cmd == SUBCOMMAND_CMD for item in self.transport.poll()):
                raise RuntimeError('unexpected subcommand reply during motion')
            status = self._check_status(self.current)
            now = self.clock()
            dt = min(.02, max(0., now-self.last_tick))
            if self.target is None or dt == 0:
                return status, self.current
            self.last_tick = now
            delta = tuple(b-a for a,b in zip(self.current,self.target))
            span = max(map(abs,delta))
            factor = min(1., self.speed*dt/span) if span else 1.
            proposed = tuple(a+factor*d for a,d in zip(self.current,delta))
            commands = build_commands(proposed,self.limits,self.kp,self.kd)
            self.transport.send_motion(commands)
            self.current = proposed
            return status, proposed
        except Exception as exc:
            self._fail(exc)
            raise

    def close(self, *, exit_mode=False):
        """Cancel host targets. Explicit normal exit only; no torque-off guarantee."""
        self.armed = False
        self.target = None
        try:
            if exit_mode and self.mode_confirmed and self.transport.connected:
                self._mode(False)
        finally:
            self.mode_confirmed = False
            self.transport.close()
