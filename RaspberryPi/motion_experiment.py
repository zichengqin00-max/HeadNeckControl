"""Finite reproducible baseline and feedback experiments on the calibrated neck."""
import argparse
from datetime import datetime
import json
import math
from pathlib import Path
import time

import numpy as np

from main import ROOT, Config, BoardMotion, HeadMapper, SerialTransport, connect_neck_board
from controller.imu_pose import imu_orientation, head_ypr
from controller.motion_log import MotionLog
from controller.servo_adapter import build_commands, convert_old_angles
from controller.serial_servo_controller import load_mapping
from motion_metrics import analyze


def trajectory(hz):
    # Same excitation, times and axis order for every comparison.
    for axis,name in enumerate(('pitch','yaw','roll')):
        for segment,seconds in [('wave',8),('rise',1),('hold',1.5),('return',1)]:
            for k in range(round(seconds*hz)):
                t = (k+1)/hz
                u = t/seconds
                blend = u*u*(3-2*u)
                value = {'wave':4*math.sin(math.tau*t/4), 'rise':4*blend,
                         'hold':4., 'return':4*(1-blend)}[segment]
                pose = [0.,0.,0.]
                pose[axis] = value
                yield name+'_'+segment, pose
    for k in range(6*hz):
        u = (k+1)/(6*hz)
        yield 'combined',[4*math.sin(math.tau*u*n)*math.sin(math.pi*u)**2 for n in (1,2,3)]


def run(path, model=None):
    Config.is_anim = True
    mapper = HeadMapper(ROOT/Config.neck_config_file)
    mapping = load_mapping(ROOT/Config.servo_mapping_file)
    profile = json.loads((ROOT/Config.live_profile_file).read_text(encoding='utf-8'))
    board = connect_neck_board(None,Path(Config.SERIAL_DEVICE),lambda port: BoardMotion(
        SerialTransport(str(port),Config.SERIAL_BAUDRATE,timeout=.005),profile['kp'],profile['kd'],profile['feedback_timeout_s']))
    log = None
    try:
        hz = Config.demo_hz
        def angles(p):
            return convert_old_angles(mapper.map(p),mapping,board.limits)
        plan = [(seg,p,angles(p)) for seg,p in trajectory(hz)]
        for _,_,target in plan:
            build_commands(target,board.limits,board.kp,board.kd)
        log = MotionLog(path)
        board.transport.status_listener = log.feedback
        board.arm()
        start = board.current
        zero = angles((0,0,0))
        deadline = time.monotonic()
        def send(seg,pose,target):
            nonlocal deadline
            time.sleep(max(0, deadline-time.monotonic()))
            status = board.send_positions(target)
            stamp = time.monotonic()
            log.command(stamp,board,pose,target,seg)
            deadline += 1/hz
            if deadline <= stamp:
                deadline = stamp+1/hz
            return status

        # Return to saved servo zeros and average a neutral orientation without
        # writing any calibration. Project the mean back onto SO(3).
        refs = []
        last = None
        for i in range(3*hz):
            u = min(1.,(i+1)/(2*hz))
            blend = u*u*(3-2*u)
            status = send('initial',None,tuple(a+(b-a)*blend for a,b in zip(start,zero)))
            if i>=2*hz and status.device_time_us!=last and status.imu_pose_available:
                refs.append(imu_orientation(status.imu[:3]))
                last=status.device_time_us
        if not refs:
            raise RuntimeError('中立位未收到有效 IMU 样本')
        left,_,right = np.linalg.svd(np.mean(refs,axis=0))
        left[:,-1] *= np.linalg.det(left@right)
        log.neutral = left@right
        last_segment = None
        correction = np.zeros(3)
        for seg,pose,baseline in plan:
            if seg!=last_segment:
                print(seg,flush=True)
                last_segment=seg
            target = baseline
            if model is not None:
                status = board.feedback()
                if not status.imu_pose_available:
                    raise RuntimeError('闭环 IMU 丢失')
                if status.device_time_us!=last:
                    y,p,r = head_ypr(imu_orientation(status.imu[:3]),log.neutral)
                    error = np.asarray(pose)-[p,y,r]
                    correction = model @ error
                    last = status.device_time_us
                corrected = np.asarray(pose)+correction
                if any(not lo<=v<=hi for v,lo,hi in zip(corrected,mapper.neck_angle_minmax[::2],mapper.neck_angle_minmax[1::2])):
                    raise RuntimeError('补偿姿态超出原始 RBF 范围')
                target = angles(corrected)
            send(seg,pose,target)
    finally:
        try:
            board.close(exit_mode=True)
        finally:
            if log:
                log.file.close()


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--csv',type=Path)
    parser.add_argument('--p-matrix',type=Path,help='已验证的 XYZ 外环比例矩阵 JSON')
    args=parser.parse_args()
    path=args.csv or ROOT/'measurements'/(datetime.now().strftime('%Y%m%d-%H%M%S')+'.csv')
    model=None
    if args.p_matrix:
        model=np.asarray(json.loads(args.p_matrix.read_text(encoding='utf-8')),dtype=float)
        if model.shape!=(3,3) or not np.isfinite(model).all():
            parser.error('需要有限 3×3 矩阵')
    print(path,flush=True)
    run(path,model)
    analyze(path)
