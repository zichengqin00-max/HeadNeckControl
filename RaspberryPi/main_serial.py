"""Ubuntu serial-protocol motion preview, using the original RBF mapper.

Run as python RaspberryPi/main_serial.py from repository root. No hardware I/O.
"""
import argparse
import json
from pathlib import Path
import time
import math
import socket
import struct
from config import Config
from controller.head_mapper import HeadMapper
from controller.serial_servo_controller import SerialServoController, load_mapping
from controller.servo_adapter import Mapping


def animation_frames(path):
    with Path(path).open(encoding='utf-8') as f:
        next(f, None)
        for number, line in enumerate(f, 2):
            if not line.strip():
                continue
            parts = line.split()
            if len(parts) < 3:
                raise ValueError(f'incomplete animation frame on line {number}')
            values = tuple(float(v) for v in parts[:3])
            if not all(math.isfinite(v) for v in values):
                raise ValueError(f'nonfinite animation frame on line {number}')
            yield values


def decode_arkit_pose(packet):
    """Original 274-byte ARKit packet: marker 42, XYZ float32 at offset 221."""
    if len(packet) != 274 or packet[0] != 42:
        raise ValueError('invalid ARKit packet')
    pose = struct.unpack_from('<fff', packet, 221)
    if not all(math.isfinite(v) for v in pose):
        raise ValueError('nonfinite ARKit pose')
    return pose


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--matrix', type=Path, default=Path(__file__).resolve().parent/'controller'/'neck_matrix_config.json')
    parser.add_argument('--mapping', type=Path, help='explicit mapping JSON; preview only')
    parser.add_argument('--speed', type=float, default=2.0)
    parser.add_argument('--kp', type=int, default=32, help='preview gain only')
    parser.add_argument('--kd', type=int, default=32, help='preview gain only')
    source = parser.add_mutually_exclusive_group()
    source.add_argument('--pose', nargs=3, type=float, default=(0,0,0), metavar=('X','Y','Z'))
    source.add_argument('--angles', nargs=8, type=float, help='eight original-space angles')
    source.add_argument('--anim', type=Path, help='original .anim file, one pass at 30 fps')
    source.add_argument('--arkit', action='store_true', help='preview ARKit UDP input')
    parser.add_argument('--bind', default='127.0.0.1', help='ARKit listen address; use explicit LAN address if needed')
    parser.add_argument('--port', type=int, default=9003)
    parser.add_argument('--seconds', type=float, default=2.0, help='preview time for static targets')
    args = parser.parse_args()
    if not math.isfinite(args.seconds) or not 0 < args.seconds <= 600:
        parser.error('seconds must be in (0, 600]')
    Config.DEBUG = True
    Config.is_anim = True  # no ARKit smoothing for static/animation preview
    mapper = HeadMapper(str(args.matrix))
    neutral = mapper.map([0.,0.,0.])
    if args.mapping:
        mapping = load_mapping(args.mapping)
        mapping_label = 'provided mapping (not hardware verified)'
    else:
        # Deliberately hypothetical, small-amplitude preview only. No generated
        # mapping file and no hardware option: never promote this to calibration.
        mapping = tuple(Mapping(i+1, v, 1, .1) for i,v in enumerate(neutral))
        mapping_label = 'hypothetical simulation mapping, NOT for hardware'
    ctrl = SerialServoController(mapping, kp=[args.kp]*8, kd=[args.kd]*8, speed=args.speed)
    print('PREVIEW ONLY; no serial connection. ' + mapping_label)
    ctrl.start()
    try:
        if args.arkit:
            Config.is_anim = False  # preserve original live smoothing
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
                sock.bind((args.bind, args.port))
                sock.setblocking(False)
                print(f'ARKit preview listening on {args.bind}:{args.port}; Ctrl+C to stop')
                index = 0
                last_rx = None
                while True:
                    latest = None
                    # Bound draining work so packet bursts cannot starve ticks.
                    for _ in range(128):
                        try:
                            packet = sock.recv(2048)
                        except BlockingIOError:
                            break
                        try:
                            latest = decode_arkit_pose(packet)
                        except ValueError:
                            continue
                    now = time.monotonic()
                    if latest is not None:
                        ctrl.put(mapper.map(list(latest)))
                        last_rx = now
                    if last_rx is not None and now-last_rx <= .5:
                        current, frame = ctrl.tick()
                        if index % 10 == 0:
                            print(json.dumps({'tick':index,'pos_deg':current,'tx_hex':frame.hex()}))
                        index += 1
                    time.sleep(.02)
        elif args.anim:
            frames = iter(animation_frames(args.anim))
            # Resample the 30 Hz source onto 50 Hz output, always latest target.
            index = 0
            next_source = 0
            while True:
                if index >= next_source:
                    try:
                        pose = next(frames)
                    except StopIteration:
                        break
                    ctrl.put(mapper.map(list(pose)))
                    next_source += 50/30
                current, frame = ctrl.tick()
                if index % 10 == 0:
                    print(json.dumps({'tick':index, 'pos_deg':current,'tx_hex':frame.hex()}))
                index += 1
                time.sleep(.02)
        else:
            if args.angles is not None:
                ctrl.put(args.angles)
            else:
                if not all(math.isfinite(v) for v in args.pose):
                    parser.error('pose must be finite')
                ctrl.put(mapper.map(list(args.pose)))
            for index in range(math.ceil(args.seconds*50)):
                current, frame = ctrl.tick()
                if index % 10 == 0 or index == math.ceil(args.seconds*50)-1:
                    print(json.dumps({'tick':index,'pos_deg':current,'tx_hex':frame.hex()}))
                time.sleep(.02)
    except KeyboardInterrupt:
        print("Preview stopped")
    finally:
        ctrl.stop()


if __name__ == '__main__':
    main()
