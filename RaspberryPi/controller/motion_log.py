"""Separate CSV events for writes and unique feedback, sharing the host monotonic clock."""
import csv
import math
from pathlib import Path

from .imu_pose import head_ypr, imu_orientation

AXES = ('yaw', 'pitch', 'roll')
FIELDS = ['event','host_s','dt_s','device_us','frame_id','out_waiting','segment',
          *['target_'+a for a in AXES], *['imu_'+a for a in AXES],
          'raw_pitch','raw_roll','raw_yaw']
for field in ('target','actual','kp','kd','load','temp','error'):
    FIELDS.extend(f'{field}_s{i}' for i in range(1,9))


class MotionLog:
    def __init__(self, path):
        path = Path(path)
        path.parent.mkdir(parents=True, exist_ok=True)
        self.file = path.open('x', encoding='utf-8', newline='')
        self.writer = csv.DictWriter(self.file, FIELDS)
        self.writer.writeheader()
        self.previous = {}
        self.device_time = None
        self.neutral = None

    def row(self, event, stamp, values):
        dt = stamp-self.previous[event] if event in self.previous else ''
        self.writer.writerow(dict(event=event,host_s=stamp,dt_s=dt,**values))
        self.previous[event] = stamp

    def feedback(self, stamp, status):
        if self.device_time == status.device_time_us:
            return
        self.device_time = status.device_time_us
        raw = status.imu[:3]
        row = dict(device_us=status.device_time_us, frame_id=status.frame_id,
                   raw_pitch=raw[0], raw_roll=raw[1], raw_yaw=raw[2])
        if self.neutral is not None and status.imu_pose_available and all(map(math.isfinite,raw)):
            row.update(zip(('imu_'+a for a in AXES),head_ypr(imu_orientation(raw),self.neutral)))
        for i,s in enumerate(status.servos,1):
            for field,value in [('actual',s.position_deg),('load',s.load),('temp',s.temperature),('error',s.error)]:
                row[f'{field}_s{i}'] = value
        self.row('rx',stamp,row)

    def command(self, stamp, board, pose, target, segment):
        row = dict(segment=segment,out_waiting=board.transport.out_waiting)
        if pose is not None:
            row.update(zip(('target_'+a for a in AXES),(pose[1],pose[0],pose[2])))
        for field,vector in [('target',target),('kp',board.kp),('kd',board.kd)]:
            for i,v in enumerate(vector,1):
                row[f'{field}_s{i}'] = round(v,2)
        self.row('tx',stamp,row)
