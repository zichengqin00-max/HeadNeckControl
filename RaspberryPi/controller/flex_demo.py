"""Reference head orientations, in the original RBF XYZ convention."""
import math


CIRCLE_PERIOD_S = 8


def eased_phase(u):
    """Integrate a cosine velocity ramp at each end, with a constant-speed middle."""
    ramp = .2
    if u > 1 - ramp:
        return 1 - eased_phase(1 - u)
    if u < ramp:
        return (u - ramp/math.pi * math.sin(math.pi*u/ramp)) / (2*(1-ramp))
    return (u - ramp/2) / (1-ramp)


def circle_pose(cone, phase):
    pitch = math.asin(math.sin(cone) * math.cos(phase))
    yaw = math.atan2(math.sin(cone) * math.sin(phase), math.cos(cone))
    return math.degrees(pitch), math.degrees(yaw), 0.


# RBF XYZ for a nod on this neck, tested in breath-direction-20261203-162025.csv.
BREATH_RBF_DIRECTION = (0.75, -0.4, 0.62)


def demo_poses(name, hz, *, breath_direction=(1., 0., 0.)):
    """Each segment excludes its starting sample and includes its endpoint."""
    yield (0., 0., 0.)

    def segment(seconds, curve, *, periodic=False):
        steps = round(seconds * hz)
        for i in range(1, steps + 1):
            u = i / steps
            phase = eased_phase(u) if periodic else u**3 * (10 - 15*u + 6*u*u)
            yield curve(phase)

    if name == 'flow':
        # A banked orbit changes continuously into a figure eight. Only the
        # entrance and exit use an envelope; phase advances through the joins.
        duration = 12
        for i in range(1, duration*hz + 1):
            t = i / hz
            phase = math.tau*t/4.5
            u = min(1., t/1.5, (duration-t)/1.5)
            envelope = u**3 * (10 - 15*u + 6*u*u)
            mix = (1 - math.cos(math.tau*t/duration)) / 2
            pitch = 18*((1-mix)*math.cos(phase) + mix*math.sin(2*phase))
            yaw = 24*math.sin(phase)
            roll = 12*math.sin(phase + math.pi/3)
            yield tuple(envelope*x for x in (pitch, yaw, roll))
        return

    cone = math.radians(30)
    if name == 'circle':
        # Ease the radius up while rotating at the same rate as the loop.
        entry = 2 * hz
        period = CIRCLE_PERIOD_S * hz
        for i in range(1, entry + 1):
            u = i / entry
            radius = cone * u**3 * (10 - 15*u + 6*u*u)
            yield circle_pose(radius, math.tau * (i-entry) / period)
        for i in range(1, period + 1):
            yield circle_pose(cone, math.tau * (i % period) / period)
        return

    if name == 'all':
        yield from segment(2, lambda u: (30*u, 0., 0.))
        yield from segment(CIRCLE_PERIOD_S, lambda u: circle_pose(cone, math.tau*u), periodic=True)
        yield from segment(2, lambda u: (30*(1-u), 0., 0.))
    if name in ('all', 'nod'):
        yield from segment(4, lambda u: (18*math.sin(2*math.tau*u), 0., 0.), periodic=True)
    if name in ('all', 'shake'):
        yield from segment(5, lambda u: (0., 20*math.sin(2*math.tau*u), 0.), periodic=True)
    if name in ('all', 'turn'):
        for a,b,seconds in [(0,28,2),(28,28,1),(28,-28,3),(-28,-28,1),(-28,0,2)]:
            yield from segment(seconds, lambda u: (0., a+(b-a)*u, 0.))
    if name in ('all', 'eight'):
        # Trace a horizontal figure eight; bank toward each crossing.
        def figure_eight(u):
            phase = math.tau*u
            return 12*math.sin(2*phase), 24*math.sin(phase), 10*math.sin(2*phase)
        yield from segment(6, figure_eight, periodic=True)
    if name in ('all', 'diagonal'):
        # Look over alternating shoulders and cross neutral on the diagonal.
        poses = [(0,0,0), (-13,21,-12), (13,-21,12), (-13,-21,12),
                 (13,21,-12), (0,0,0)]
        for start, end in zip(poses, poses[1:]):
            yield from segment(1.6, lambda u: tuple(a+(b-a)*u for a,b in zip(start,end)))
    if name in ('all', 'tilt'):
        # Tilt to listen, nod while tilted, then mirror on the opposite side.
        for side in (1, -1):
            yield from segment(1, lambda u: (0., 8*side*u, 20*side*u))
            yield from segment(2, lambda u: (12*math.sin(math.tau*u), 8*side, 20*side), periodic=True)
            yield from segment(1, lambda u: (0., 8*side*(1-u), 20*side*(1-u)))

    if name in ('all', 'breath'):
        # Shorter inhale, longer exhale; quintic ramps meet at zero speed and acceleration.
        for _ in range(2 if name == 'all' else 1):
            yield from segment(1.8, lambda u: tuple(6*u*d for d in breath_direction))
            yield from segment(3.2, lambda u: tuple(6*(1-u)*d for d in breath_direction))

    if name == 'roll':
        for start, end in ((0., 8.), (8., -8.), (-8., 0.)):
            duration = abs(end-start)/4
            yield from segment(duration, lambda u: (0., 0., start+(end-start)*u))
