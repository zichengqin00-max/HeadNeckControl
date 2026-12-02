"""Explicit read-only raw frame monitor. Does not send board commands."""
import argparse
import time
from controller.serial_transport import SerialTransport


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', default='/dev/ttyACM0')
    parser.add_argument('--baud', type=int, default=115200)
    parser.add_argument('--seconds', type=float, default=3)
    args = parser.parse_args()
    if not 0 < args.seconds <= 60:
        parser.error('--seconds must be in (0, 60]')
    with SerialTransport(args.port, args.baud) as transport:
        end = time.monotonic() + args.seconds
        seen = set()
        while time.monotonic() < end:
            for item in transport.poll():
                f = item.frame
                if f.cmd not in seen:
                    print(f'RX cmd={f.cmd} id={f.frame_id} len={len(f.payload)} payload={f.payload.hex(" ")}')
                    seen.add(f.cmd)
        print(f'RX frames={transport.rx_count}; rejected={transport.rejected_frames}; '
              f'fresh status frame={transport.status_frame_fresh()} (not board readiness)')


if __name__ == '__main__':
    main()
