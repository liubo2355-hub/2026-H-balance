"""Compare equal task-time windows, preserving all samples inside each window."""
from pathlib import Path
import hashlib
import json
import numpy as np
import pandas as pd

source = Path(r'D:\09_BrowserDownload\ChromeDownload\20260919_112019_950e7f (1).csv')
d = pd.read_csv(source)
valid = (d['mode'] == 5) & (d.phase == 1) & (d.pid_valid == 1) & (d.tracking_samples > 0)
d['run'] = (valid & (~valid.shift(fill_value=False) | (d.task_elapsed_ms.diff() < 0) |
                    (d.tracking_samples.diff() < 0))).cumsum()
result = dict(source=str(source), sha256=hashlib.sha256(source.read_bytes()).hexdigest(), runs=[])
for run in (6, 7):
    s = d[valid & (d.run == run)].drop_duplicates('tracking_samples').copy()
    s['t'] = s.task_elapsed_ms / 1000
    item = dict(run=run, range_s=[float(s.t.iloc[0]), float(s.t.iloc[-1])],
                gains=s[['kp_used','kd_used','kff_used']].drop_duplicates().to_dict('records'), windows=[])
    for start, end in ((0,152), (40,152), (100,152)):
        assert s.t.iloc[0] < .1 and s.t.iloc[-1] >= end
        q = s[(s.t >= start) & (s.t < end)]
        e = q.tracking_error
        X = np.c_[np.ones(len(q)), np.sin(np.pi*q.t/2), np.cos(np.pi*q.t/2)]
        b = np.linalg.lstsq(X, q.ball_pos, rcond=None)[0]
        item['windows'].append(dict(range_s=[start,end], rows=len(q),
            mean_error_mm=float(e.mean()), rms_mm=float(np.sqrt(np.mean(e**2))),
            max_abs_error_mm=float(e.abs().max()), min_error_mm=float(e.min()), max_error_mm=float(e.max()),
            over15_fraction=float((e.abs()>15).mean()),
            controller_over15_fraction=float((q.tracking_violations.iloc[-1]-q.tracking_violations.iloc[0]) /
                (q.tracking_samples.iloc[-1]-q.tracking_samples.iloc[0])),
            fitted_amplitude_mm=float(np.hypot(b[1],b[2])),
            fitted_lag_ms=float(-np.arctan2(b[2],b[1])*2000/np.pi),
            angle_error_rms_deg=float(np.sqrt(np.mean(q.angle_err**2))),
            mcu_max_since_task_start_mm=float(q.tracking_max_error.iloc[-1]),
            worst_samples=q.loc[e.abs().nlargest(5).index,
                ['t','ball_pos','tracking_error','profile_velocity','angle_err']].to_dict('records')))
    result['runs'].append(item)
Path(__file__).with_name('statistics.json').write_text(json.dumps(result,indent=2),encoding='utf-8')
for run in result['runs']:
    print('run',run['run'],'gains',run['gains'])
    for w in run['windows']:
        print(w['range_s'], 'RMS',round(w['rms_mm'],3),'peak',w['max_abs_error_mm'],
              'over15%',round(100*w['over15_fraction'],3))
