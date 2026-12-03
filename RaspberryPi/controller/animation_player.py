"""Finite animation playback, one serial owner. No direct serial writes here."""
import math
import time
from .motion_sources import validate_pose


def scaled_frames(frames, amplitude=1.0, limit=None):
    if not math.isfinite(amplitude) or not 0 < amplitude <= 1:
        raise ValueError('amplitude must be in (0, 1]')
    if limit is not None and (type(limit) is not int or limit < 1):
        raise ValueError('limit must be a positive integer')
    result = []
    for pose in frames:
        if len(pose) != 3 or not all(math.isfinite(v) for v in pose):
            raise ValueError('invalid animation pose')
        result.append(tuple(amplitude*v for v in pose))
        if limit is not None and len(result) >= limit:
            break
    if not result:
        raise ValueError('empty animation')
    return tuple(result)


def plan_targets(poses, mapper, mapping, limits, profile):
    """Reject the entire selected trajectory on the first invalid frame."""
    result = []
    for index, pose in enumerate(poses, 1):
        try:
            result.append(validate_pose(pose, mapper, mapping, limits, profile))
        except (ValueError, TypeError) as exc:
            raise ValueError(f'animation frame {index}: {exc}') from exc
    if not result:
        raise ValueError('empty animation')
    return tuple(result)


def play(live, mapper, poses, *, fps=30, clock=time.monotonic,
         sleep=time.sleep, progress=None):
    """One pass, preserve every source frame; stretch time to respect motor limits.

    LiveMotion must already be initialized and armed. It owns actual TX and
    feedback supervision. A playback exception must terminate the session.
    """
    if not math.isfinite(fps) or not 0 < fps <= 30:
        raise ValueError('source fps must be in (0, 30]')
    # Recheck with effective board limits before any motion frame.
    targets = plan_targets(poses, mapper, live.mapping, live.limits, live.profile)
    for index, (pose, target) in enumerate(zip(poses, targets), 1):
        start = clock()
        span = max(abs(a-b) for a,b in zip(live.current, target))
        deadline = start + max(2., 4*span/live.speed + 2.)
        live.set_pose(pose, mapper)
        while True:
            if clock() >= deadline:
                raise TimeoutError(f'animation frame {index}: motion timeout')
            tick_start = clock()
            status, current = live.tick()
            command_reached = max(abs(a-b) for a,b in zip(current,target)) <= 1e-7
            measured_reached = max(abs(a-b) for a,b in zip(status.positions_deg,target)) <= live.max_error
            if command_reached and measured_reached and clock()-start >= 1/fps:
                break
            sleep(max(0., .02-(clock()-tick_start)))
        if progress is not None:
            progress(index, len(targets), status)
    return len(targets)
