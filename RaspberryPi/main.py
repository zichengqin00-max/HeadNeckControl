"""终端八路颈部控制。"""
import argparse
from contextlib import closing
import json
import math
from itertools import repeat
import statistics
from pathlib import Path
import sys
import time

from config import Config
from controller.animation_player import scaled_frames
from controller.flex_demo import BREATH_RBF_DIRECTION, CIRCLE_PERIOD_S, demo_poses
from controller.head_mapper import HeadMapper
from controller.imu_pose import head_direction, imu_orientation
from controller.motion_log import MotionLog
from controller.live_motion import BoardMotion
from controller.serial_servo_controller import load_mapping
from controller.serial_transport import SerialTransport
from controller.servo_adapter import build_commands, convert_old_angles
from input.terminal_tracking import arkit_poses, camera_poses
from main_serial import animation_frames

ROOT = Path(__file__).resolve().parent


def demo_frames(lead, targets, repeat_from=1):
    yield from lead
    yield from targets
    while True:
        for index in range(repeat_from, len(targets)):
            yield targets[index]


def play(board, targets, hz, *, continuous=False, trace_poses=None, log=None, show_trace=True):
    interval = 1 / hz
    deadline = time.monotonic()
    total = None if continuous else len(targets)
    stamps = []
    feedback_frames = 0
    previous_time = None
    next_trace = deadline
    imu_zero = None
    for index, target in enumerate(targets, 1):
        time.sleep(max(0, deadline - time.monotonic()))
        status = board.send_positions(target)
        sent = time.monotonic()
        stamps.append(sent)
        if trace_poses is not None:
            pose = next(trace_poses)
            if log is not None:
                log.command(sent,board,pose,target,'motion' if pose is not None else 'initial')
            if pose is not None and sent >= next_trace and status.imu_pose_available:
                angles = status.imu[:3]
                if all(math.isfinite(v) for v in angles):
                    orientation = imu_orientation(angles)
                    if imu_zero is None:
                        imu_zero = orientation
                        if log is not None:
                            log.neutral = orientation
                    dy, dp = head_direction(orientation, imu_zero)
                    if show_trace:
                        print(f'TRACE {pose[1]:.3f} {pose[0]:.3f} {dy:.3f} {dp:.3f}', flush=True)
                    next_trace = sent + .04
        if status.device_time_us != previous_time:
            feedback_frames += 1
            previous_time = status.device_time_us
        if index == 1 or index % hz == 0 or index == total:
            progress = str(index) if continuous else f'{index}/{total}'
            print(f'{progress} 实测角 {status.positions_deg} '
                  f'IMU {tuple(round(x,2) for x in status.imu[:3])} '
                  f'最高温度 {max(s.temperature for s in status.servos)}', flush=True)
        deadline += interval
        if deadline <= sent:
            deadline = sent + interval
        if continuous and len(stamps) == hz + 1:
            report_timing(stamps, feedback_frames)
            stamps = [sent]
            feedback_frames = 1
    time.sleep(interval)
    report_timing(stamps, feedback_frames)


def report_timing(stamps, feedback_frames):
    gaps = [1000*(b-a) for a,b in zip(stamps, stamps[1:])]
    if gaps:
        print(f'实发 {(len(stamps)-1)/(stamps[-1]-stamps[0]):.2f} Hz，帧间隔中位数 '
              f'{statistics.median(gaps):.2f} ms，P99 {sorted(gaps)[int(.99*(len(gaps)-1))]:.2f} ms，'
              f'最大 {max(gaps):.2f} ms；观测到的新反馈 '
              f'{(feedback_frames-1)/(stamps[-1]-stamps[0]):.1f} Hz', flush=True)


def connect_neck_board(device, preferred, make_board):
    """Keep the validated serial session open through arming."""
    def connect(path, match_ranges=False):
        board = make_board(path)
        try:
            params, _ = board.initialize()
            if match_ranges:
                for axis, param in zip(board.local, params):
                    if (abs(axis.minimum - param.minimum) > .01 or
                            abs(axis.maximum - param.maximum) > .01):
                        raise ValueError(f'S{param.channel} 行程 {param.minimum:g}–{param.maximum:g}°，'
                                         f'本机标定 {axis.minimum:g}–{axis.maximum:g}°')
            return board
        except BaseException:
            board.close()
            raise

    if device or preferred.exists():
        return connect(Path(device) if device else preferred)
    matches = []
    failures = []
    try:
        for path in sorted(preferred.parent.glob('usb-Head_Controller_Head_Controller_CDC_*-if00')):
            try:
                matches.append(connect(path, match_ranges=True))
            except (OSError, RuntimeError, ValueError) as exc:
                failures.append(f'{path.name}：{exc}')
        if len(matches) == 1:
            return matches.pop()
        if matches:
            raise RuntimeError('有多块控制板的八路标定相同，请用 --device 指定目标串口。')
        raise OSError('未找到标定兼容的颈部控制板。' + ('；'.join(failures) or 'USB 未枚举到 Head Controller。'))
    finally:
        for candidate in matches:
            candidate.close()


def main(argv=None, *, camera_preview=None):
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group()
    source.add_argument('--anim', type=Path)
    source.add_argument('--camera', metavar='DEVICE')
    source.add_argument('--demo', choices=('all','circle','nod','shake','turn','eight','diagonal','tilt','flow','breath','roll'))
    source.add_argument('--arkit', action='store_true')
    parser.add_argument('--demo-hz', type=int, choices=(200,250,333,400,500,625,800,1000,1250), default=Config.demo_hz)
    parser.add_argument('--record',type=Path,help='记录动画或演示的 TX/RX CSV')
    parser.add_argument('--device', help='指定串口；默认自动识别颈部控制板')
    parser.add_argument('--matrix', type=Path, default=ROOT/Config.neck_config_file)
    parser.add_argument('--mapping', type=Path, default=ROOT/Config.servo_mapping_file)
    parser.add_argument('--profile', type=Path, default=ROOT/Config.live_profile_file)
    parser.add_argument('--limit-frames', type=int)
    parser.add_argument('--trace-pose', action='store_true', help=argparse.SUPPRESS)
    parser.add_argument('--amplitude', type=float, default=1.)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--hardware', action='store_true')
    mode.add_argument('--check', action='store_true', help='离线计算，不连接舵机')
    args = parser.parse_args(argv)
    menu = not (args.anim or args.camera or args.arkit or args.demo)
    if menu:
        print('1. 摄像头追踪\n2. 播放原始动画\n3. 离线中立位测试\n4. 退出\n5. iOS ARKit 追踪\n6. 脖子灵活度演示（2 ms / 500 Hz）')
        choice = input('输入数字: ').strip()
    else:
        choice = '6' if args.demo else '1' if args.camera else '5' if args.arkit else '2'
    if args.record and choice not in ('2','6'):
        parser.error('--record 用于动画或演示')
    if choice == '4':
        return 0
    if choice not in ('1','2','3','5','6'):
        parser.error('无效选项')
    Config.DEBUG = args.check or choice == '3' or (choice == '2' and not menu and not args.hardware)
    Config.is_anim = choice in ('2','3','6')
    mapper = HeadMapper(str(args.matrix))
    mapping = load_mapping(args.mapping)
    profile = json.loads(args.profile.read_text(encoding='utf-8'))
    def make_board(port):
        return BoardMotion(SerialTransport(str(port), Config.SERIAL_BAUDRATE, timeout=.005),
                           profile['kp'], profile['kd'], profile['feedback_timeout_s'])

    board = make_board(args.device or Config.SERIAL_DEVICE)

    def initialize_board():
        nonlocal board
        board = connect_neck_board(args.device, Path(Config.SERIAL_DEVICE), make_board)

    def target(pose, limits):
        return convert_old_angles(mapper.map(pose), mapping, limits)

    log = None
    try:
        if choice == '3':
            print(target((0,0,0), board.local))
        elif choice in ('2','6'):
            demo = choice == '6'
            if demo and not Config.DEBUG and args.limit_frames is not None:
                parser.error('实体演示循环运行；--limit-frames 仅适用于演示的离线预检')
            hz = args.demo_hz if demo else Config.anim_fps
            frames = demo_poses(args.demo or 'all', hz) if demo else animation_frames(args.anim or ROOT/Config.anim_file)
            poses = scaled_frames(frames,
                                  args.amplitude, args.limit_frames)
            commands = poses
            if demo and (args.demo or 'all') in ('breath', 'all'):
                frames = demo_poses(args.demo or 'all', hz, breath_direction=BREATH_RBF_DIRECTION)
                commands = scaled_frames(frames, args.amplitude, args.limit_frames)
            targets = [target(pose, board.local) for pose in commands]
            if Config.DEBUG:
                print(f'离线预检 {len(targets)} 帧，各轴最小/最大角度')
                for i, axis in enumerate(zip(*targets), 1):
                    print(f'S{i} {min(axis):.2f} / {max(axis):.2f}')
                return 0
            initialize_board()
            for row in targets:
                build_commands(row, board.limits, board.kp, board.kd)
            if args.record:
                log = MotionLog(args.record)
                board.transport.status_listener = log.feedback
            board.arm()
            trace_poses = iter(poses) if log else None
            if demo:
                # Blend from the measured starting position into the first neutral frame.
                steps = 2 * hz
                start = board.current
                lead = []
                for i in range(steps):
                    u = i / steps
                    blend = u*u*(3-2*u)
                    lead.append(tuple(a+(b-a)*blend for a,b in zip(start, targets[0])))
                repeat_from = len(targets) - CIRCLE_PERIOD_S * hz if args.demo == 'circle' else 1
                if args.trace_pose or log:
                    trace_poses = demo_frames(repeat(None, steps), poses, repeat_from)
                targets = demo_frames(lead, targets, repeat_from)
                print('循环演示已开始。按 Ctrl+C 或界面「停止」结束。', flush=True)
            play(board, targets, hz, continuous=demo, trace_poses=trace_poses, log=log, show_trace=args.trace_pose)
        else:
            poses = camera_poses(args.camera, camera_preview) if choice == '1' else arkit_poses()
            count = 0
            with closing(poses):
                for pose in poses:
                    if pose is None:
                        if board.armed:
                            board.feedback()
                        continue
                    if not Config.DEBUG and not board.armed:
                        initialize_board()
                        board.arm()
                    positions = target(pose, board.limits or board.local)
                    if not Config.DEBUG:
                        status = board.send_positions(positions)
                    count += 1
                    if count == 1 or count % (3 if camera_preview else 30) == 0:
                        print('姿态 XYZ（俯仰 / 偏航 / 横滚）', tuple(round(x, 2) for x in pose),
                              '映射输入', tuple(round(x, 2) for x in mapper.neck_prev_rot), flush=True)
                        if camera_preview and Config.DEBUG:
                            print('八路目标 °', tuple(round(x, 2) for x in positions), flush=True)
                        if not Config.DEBUG:
                            print(f'第 {count} 帧 目标 {tuple(round(x,2) for x in positions)} '
                                  f'实测 {status.positions_deg} IMU {tuple(round(x,2) for x in status.imu[:3])} '
                                  f'最高温度 {max(s.temperature for s in status.servos)}', flush=True)
                    if args.limit_frames and count >= args.limit_frames:
                        break
    finally:
        try:
            board.close(exit_mode=True)
        finally:
            if log:
                log.file.close()
                from motion_metrics import analyze
                try:
                    analyze(args.record)
                except ValueError as exc:
                    print(f'记录未完成：{exc}', file=sys.stderr)
    return 0


if __name__ == '__main__':
    try:
        raise SystemExit(main())
    except KeyboardInterrupt:
        print('已停止发送')
        raise SystemExit(130)
    except (ValueError, OSError, RuntimeError, ImportError) as exc:
        sys.exit(f'运行失败：{exc}')
