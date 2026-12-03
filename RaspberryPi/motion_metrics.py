"""Analyze motion CSV on the feedback timeline using the previous completed write."""
import argparse
import csv
import json
from pathlib import Path

import numpy as np

from controller.motion_log import AXES


def vector(rows, prefix):
    return np.array([[float(r[prefix+a]) for a in AXES] for r in rows])


def analyze(path):
    with path.open(encoding='utf-8',newline='') as f:
        rows=list(csv.DictReader(f))
    tx=[r for r in rows if r['event']=='tx']
    rx=[r for r in rows if r['event']=='rx' and r['imu_pitch']]
    if not tx or not rx:
        raise ValueError('没有共同的目标和反馈记录')
    write_times=np.array([float(r['host_s']) for r in tx])
    read_times=np.array([float(r['host_s']) for r in rx])
    index=np.searchsorted(write_times,read_times,side='right')-1
    pairs=[(tx[i],r) for i,r in zip(index,rx) if i>=0 and tx[i]['target_pitch']]
    if not pairs:
        raise ValueError('无有效时间重叠')
    targets,actual=zip(*pairs)
    u=vector(targets,'target_')
    y=vector(actual,'imu_')
    t=np.array([float(r['host_s']) for r in actual])
    e=(y-u+180)%360-180
    seg=np.array([r['segment'] for r in targets])
    report={'alignment':'host RX time, last completed TX (USB latency included)',
            'tx_hz':(len(tx)-1)/(write_times[-1]-write_times[0]),
            'tx_gap_p99_ms':float(np.percentile(np.diff(write_times)*1000,99)),
            'max_tx_queue_bytes':max(int(r['out_waiting']) for r in tx),
            'rx_samples_analyzed':len(t),'axes':{}}
    if len(t)>1:
        report['observed_feedback_hz']=(len(t)-1)/(t[-1]-t[0])
    for j,axis in enumerate(AXES):
        d={'mae_deg':float(np.abs(e[:,j]).mean()),'rmse_deg':float(np.sqrt(np.mean(e[:,j]**2))),
           'max_abs_deg':float(abs(e[:,j]).max())}
        wave=seg==(axis+'_wave')
        if wave.sum()>3:
            # Fit at the known 4-second period on the actual sample timestamps.
            tw=t[wave]-t[wave][0]
            w=2*np.pi/4
            design=np.column_stack([np.sin(w*tw),np.cos(w*tw),np.ones(len(tw))])
            coeff=np.linalg.lstsq(design,np.column_stack([u[wave,j],y[wave]]),rcond=None)[0]
            amp=np.hypot(coeff[0],coeff[1])
            phase=np.arctan2(coeff[1],coeff[0])
            lag=(phase[0]-phase[j+1]+np.pi)%(2*np.pi)-np.pi
            d.update(amplitude_error_deg=float(amp[j+1]-amp[0]),phase_lag_deg=float(np.rad2deg(lag)),
                     phase_equivalent_delay_s=float(lag/w),
                     cross_axis_amplitude_deg={a:float(amp[i+1]) for i,a in enumerate(AXES) if i!=j})
        hold=seg==(axis+'_hold')
        if hold.any():
            tail=hold & (t>=t[hold][-1]-.5)
            d['steady_error_deg']=float(e[tail,j].mean())
        rise=seg==(axis+'_rise')
        if rise.any() and hold.any():
            transition=rise|hold
            tr=t[transition]
            def crossing(values):
                idx=np.flatnonzero((values[:-1]<2)&(values[1:]>=2))
                if not len(idx):
                    return None
                k=idx[0]
                return tr[k]+(tr[k+1]-tr[k])*(2-values[k])/(values[k+1]-values[k])
            a,b=crossing(u[transition,j]),crossing(y[transition,j])
            d['half_target_delay_s']=None if a is None or b is None else float(b-a)
        report['axes'][axis]=d
    output=path.with_suffix('.metrics.json')
    output.write_text(json.dumps(report,ensure_ascii=False,indent=2,allow_nan=False)+'\n',encoding='utf-8')
    print(output)
    return report


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('csv',type=Path)
    analyze(p.parse_args().csv)
