"""Create a draft mapping from the original RBF neutral; check files offline."""
import argparse
import json
from pathlib import Path
from config import Config
from controller.head_mapper import HeadMapper
from controller.live_motion import LiveMotion
from controller.servo_adapter import Axis
from controller.motion_sources import preflight
from controller.serial_transport import SerialTransport
from main_serial import animation_frames

ROOT=Path(__file__).resolve().parent


def draft(mapper):
    neutral=mapper.map([0.,0.,0.])
    return {f'S{i}':dict(source_channel=None,old_zero=None,direction=None,scale=None) for i in range(1,9)},neutral


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--matrix',type=Path,default=ROOT/'controller'/'neck_matrix_config.json')
    p.add_argument('--mapping',type=Path,default=ROOT/'controller'/'servo_mapping.json')
    p.add_argument('--profile',type=Path,default=ROOT/'controller'/'live_profile.json')
    p.add_argument('--anim',type=Path)
    p.add_argument('operation',choices=['draft','check'])
    args=p.parse_args()
    Config.DEBUG,Config.is_anim=True,True
    mapper=HeadMapper(str(args.matrix))
    if args.operation=='draft':
        mapping,neutral=draft(mapper)
        # Do not overwrite an existing calibration.
        if args.mapping.exists() or args.profile.exists(): p.error('mapping/profile already exists; no files overwritten')
        with args.mapping.open('x',encoding='utf-8') as f: json.dump(mapping,f,indent=2)
        with args.profile.open('x',encoding='utf-8') as f: f.write((ROOT/'controller'/'live_profile.template.json').read_text())
        print('Original RBF neutral by source channel:', [round(v,4) for v in neutral])
        print('Fill physical channel mapping, direction, measured scale and verified neutral; drafts are NOT hardware-enabled.')
    else:
        live=LiveMotion.from_files(SerialTransport(),args.mapping,args.profile)
        limits=tuple(Axis(a.zero,max(a.minimum,a.zero-live.radius),min(a.maximum,a.zero+live.radius)) for a in live.local)
        # Numerical preflight only. The actual device limits are checked during initialization.
        bounds=live.pose_bounds
        poses=[(0.,0.,0.)]+[tuple(v if j==i else 0. for j in range(3)) for i,pair in enumerate(bounds) for v in pair]
        print('Neutral and axis endpoints checked:',preflight(poses,mapper,live.mapping,limits,live.profile))
        if args.anim: print('Animation frames checked:',preflight(animation_frames(args.anim),mapper,live.mapping,limits,live.profile))
        print('OFFLINE ONLY. Not evidence of safe tendon tension or physical workspace.')

if __name__=='__main__': main()
