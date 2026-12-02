"""Finite motion sources and offline preflight. No serial I/O."""
import math
from .servo_adapter import build_commands, convert_old_angles


def wave_pose(t, axis, amplitude, period):
    if axis not in range(4) or not all(math.isfinite(v) for v in (t, amplitude, period)) or amplitude <= 0 or period <= 0 or t < 0:
        raise ValueError('invalid wave parameters')
    # All components start/end at zero (one cycle), including composite.
    phase = 2*math.pi*t/period
    return tuple(amplitude*math.sin(phase*(i+1 if axis==3 else 1)) if axis in (i,3) else 0. for i in range(3))


def validate_pose(pose, mapper, mapping, limits, profile):
    pose = tuple(pose)
    if len(pose)!=3 or not all(math.isfinite(v) for v in pose):
        raise ValueError('invalid XYZ pose')
    for i, (v, bounds) in enumerate(zip(pose,profile['xyz_bounds_deg'])):
        lo,hi=mapper.neck_angle_minmax[2*i:2*i+2]
        if not (lo <= v <= hi and bounds[0] <= v <= bounds[1]):
            raise ValueError(f'XYZ axis {i+1} outside mapper/confirmed workspace')
    target=convert_old_angles(mapper.map(list(pose)),mapping,limits)
    build_commands(target,limits,profile['kp'],profile['kd'])
    return target


def preflight(poses, mapper, mapping, limits, profile):
    count=0
    for pose in poses:
        validate_pose(pose,mapper,mapping,limits,profile)
        count+=1
    if not count:
        raise ValueError('empty trajectory')
    return count
