"""Head direction for the Y-forward, Z-up IMU mount."""
import math

import numpy as np


def imu_orientation(angles):
    """Body to world, using the protocol's pitch, roll, yaw in degrees (ZYX)."""
    pitch, roll, yaw = map(math.radians, angles)
    cp, cr, cy = map(math.cos, (pitch, roll, yaw))
    sp, sr, sy = map(math.sin, (pitch, roll, yaw))
    return np.array([
        [cy*cp, cy*sp*sr - sy*cr, cy*sp*cr + sy*sr],
        [sy*cp, sy*sp*sr + cy*cr, sy*sp*cr - cy*sr],
        [-sp, cp*sr, cp*cr],
    ])


def head_direction(orientation, neutral):
    """Azimuth (+left about Z) and elevation (+up), relative to neutral."""
    x, y, z = neutral.T @ orientation[:, 1]
    return math.degrees(math.atan2(-x, y)), math.degrees(math.atan2(z, math.hypot(x, y)))


def head_ypr(orientation, neutral):
    """Relative Rz(yaw) Rx(elevation) Ry(bank), Y forward, Z up."""
    relative = neutral.T @ orientation
    yaw, pitch = head_direction(orientation, neutral)
    bank = math.degrees(math.atan2(-relative[2, 0], relative[2, 2]))
    return yaw, pitch, bank
