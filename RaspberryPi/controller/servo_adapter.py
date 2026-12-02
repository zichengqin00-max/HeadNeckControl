"""Offline position conversion, conservative intersection of known ranges.
No serial I/O. Joint-wise bounds do NOT establish safe tendon combinations.
"""
from dataclasses import dataclass
import math
import json
from pathlib import Path
from .board_protocol import ServoCommand


@dataclass(frozen=True)
class Axis:
    zero: float
    minimum: float
    maximum: float

    def __post_init__(self):
        if not (all(math.isfinite(v) for v in (self.zero, self.minimum, self.maximum))
                and 0 <= self.minimum < self.maximum <= 360
                and self.minimum <= self.zero <= self.maximum):
            raise ValueError('invalid axis range')


def load_local_limits(path=None):
    path = path or Path(__file__).with_name('servo_limits.json')
    data = json.loads(Path(path).read_text())
    if set(data) != {f'S{i}' for i in range(1, 9)}:
        raise ValueError('expected S1 through S8')
    return tuple(Axis(**data[f'S{i}']) for i in range(1, 9))


def effective_limits(local, parameters):
    """Reject unknown or conflicting board ranges, rather than widening limits."""
    if len(local) != 8 or len(parameters) != 8:
        raise ValueError('eight channels required')
    out = []
    for i, (axis, p) in enumerate(zip(local, parameters), 1):
        if p.channel != i or not p.range_valid:
            raise ValueError(f'S{i}: missing or invalid board parameters')
        out.append(Axis(axis.zero, max(axis.minimum, p.minimum),
                        min(axis.maximum, p.maximum)))
    return tuple(out)


def build_commands(positions_deg, limits, kp, kd):
    """All eight physical target positions, no clamping or implicit gain defaults."""
    if not all(len(v) == 8 for v in (positions_deg, limits, kp, kd)):
        raise ValueError('eight values per field required')
    result = []
    for i, (position, axis, p, d) in enumerate(zip(positions_deg, limits, kp, kd), 1):
        if not math.isfinite(position) or not axis.minimum <= position <= axis.maximum:
            raise ValueError(f'S{i}: target outside effective range')
        raw = round(position * 100)
        if not axis.minimum <= raw / 100 <= axis.maximum:
            raise ValueError(f'S{i}: quantized target outside effective range')
        result.append(ServoCommand(raw, p, d))
    return tuple(result)


@dataclass(frozen=True)
class Mapping:
    source_channel: int  # 1-based original RBF output index
    old_zero: float
    direction: int
    scale: float

    def __post_init__(self):
        if (type(self.source_channel) is not int or not 1 <= self.source_channel <= 8
                or type(self.direction) is not int or self.direction not in (-1, 1)
                or not math.isfinite(self.old_zero) or not 0 <= self.old_zero <= 180
                or not math.isfinite(self.scale) or self.scale <= 0):
            raise ValueError('unconfirmed/invalid old-to-new mapping')


def convert_old_angles(angles, mapping, limits):
    """Only for explicitly supplied channel/zero/direction/scale conversion."""
    if len(angles) != 8 or len(mapping) != 8 or len(limits) != 8:
        raise ValueError('eight channels required')
    if {m.source_channel for m in mapping} != set(range(1, 9)):
        raise ValueError('source channels must form a permutation')
    if not all(math.isfinite(a) and 0 <= a <= 180 for a in angles):
        raise ValueError('invalid original angles')
    out = tuple(axis.zero + m.direction * m.scale *
                (angles[m.source_channel - 1] - m.old_zero)
                for m, axis in zip(mapping, limits))
    for i, (v, axis) in enumerate(zip(out, limits), 1):
        if not math.isfinite(v) or not axis.minimum <= v <= axis.maximum:
            raise ValueError(f'S{i}: mapped target outside range')
    return out
