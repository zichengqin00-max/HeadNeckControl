"""Explicit hardware entry. Single bounded pose, no automatic movement on connect."""
import argparse
from pathlib import Path
import time
from config import Config
from controller.head_mapper import HeadMapper
from controller.live_motion import LiveMotion, positive
from controller.serial_transport import SerialTransport


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--device', default='/dev/ttyACM0')
    p.add_argument('--mapping', type=Path, required=True)
    p.add_argument('--profile', type=Path, required=True)
    p.add_argument('--matrix', type=Path, default=Path(__file__).resolve().parent/'controller'/'neck_matrix_config.json')
    p.add_argument('--pose', type=float, nargs=3, required=True, metavar=('X','Y','Z'))
    p.add_argument('--seconds', type=float, default=2.)
    p.add_argument('--hardware', action='store_true', required=True)
    args = p.parse_args()
    positive(args.seconds, 'duration', 30)
    Config.DEBUG, Config.is_anim = True, True
    mapper = HeadMapper(str(args.matrix))
    live = LiveMotion.from_files(SerialTransport(args.device, timeout=.005), args.mapping, args.profile)
    # Validate requested pose before opening the port or requesting a mode.
    if any(not a <= v <= b for v,(a,b) in zip(args.pose,live.pose_bounds)):
        p.error('pose outside confirmed workspace')
    print('Requested XYZ pose:', args.pose, 'duration:', args.seconds)
    print('Only proceed with supported load, verified workspace and physical power cutoff available.')
    # Confirm before connection so serial feedback cannot accumulate while waiting for input.
    if input('Type ARM AND MOVE to initialize, request debug mode, and execute: ') != 'ARM AND MOVE':
        return
    normal = False
    try:
        live.initialize()
        print('Parameters and calibration flag read. No motion sent.')
        live.arm()
        print('Measured starting positions:', live.current)
        live.set_pose(args.pose, mapper)
        deadline = time.monotonic()+args.seconds
        while time.monotonic()<deadline:
            start = time.monotonic()
            live.tick()
            time.sleep(max(0., .02-(time.monotonic()-start)))
        normal = True
    except KeyboardInterrupt:
        print('Host motion transmission cancelled. Hardware may retain last target.')
    finally:
        # No mode command on a fault/cancellation. Explicit normal mode exit only.
        live.close(exit_mode=normal)


if __name__ == '__main__':
    main()
