"""Read the exported capture without changing it; split restarts before comparing."""
from pathlib import Path
import hashlib
import json
import numpy as np
import pandas as pd

source = Path(r'D:\09_BrowserDownload\ChromeDownload\20260919_112019_950e7f.csv')
d = pd.read_csv(source)
valid = (d['mode'] == 5) & (d.phase == 1) & (d.pid_valid == 1) & (d.tracking_samples > 0)
d['run'] = (valid & (~valid.shift(fill_value=False) |
                    (d.task_elapsed_ms.diff() < 0) | (d.tracking_samples.diff() < 0))).cumsum()
result = {'source': str(source), 'sha256': hashlib.sha256(source.read_bytes()).hexdigest(), 'runs': []}
for run, s in d[valid].groupby('run'):
    s = s.drop_duplicates('tracking_samples').copy()
    s['t'] = s.task_elapsed_ms / 1000
    X = np.c_[np.sin(np.pi*s.t/2), np.cos(np.pi*s.t/2)]
    coefficients = np.linalg.lstsq(X, s.ff_out, rcond=None)[0]
    item = dict(run=int(run), rows=len(s), range_s=[float(s.t.iloc[0]), float(s.t.iloc[-1])],
                inferred_lead_ms=float(np.arctan2(-coefficients[1], -coefficients[0])*2000/np.pi), windows=[])
    # Fixed complete task-cycle windows shared by runs 2 and 3; startup kept separate.
    for start, end in [(0, 40), (40, 100), (100, 116), (40, 116)]:
        if s.t.iloc[0] >= start + .1 or s.t.iloc[-1] < end:
            continue
        q = s[(s.t >= start) & (s.t < end)]
        e = q.tracking_error
        item['windows'].append(dict(range_s=[start, end], rows=len(q),
            mean_error_mm=float(e.mean()), rms_mm=float(np.sqrt(np.mean(e**2))),
            min_error_mm=float(e.min()), max_error_mm=float(e.max()),
            exceed15_fraction=float((e.abs() > 15).mean()),
            bias_range_deg=[float(q.bias_deg.min()), float(q.bias_deg.max())],
            bias_at_limit_fraction=float((q.bias_deg.abs() >= 1.9999).mean()),
            bias_blocked_fraction=float(q.bias_blocked.mean())))
    item['completed_cycles'] = s.loc[s.bias_cycles.diff() > 0,
        ['t', 'bias_deg', 'cycle_mean_error', 'bias_cycles', 'bias_blocked']].to_dict('records')
    result['runs'].append(item)
out = Path(__file__).with_name('csv_statistics.json')
out.write_text(json.dumps(result, ensure_ascii=False, indent=2), encoding='utf-8')
print(json.dumps([{k:v for k,v in r.items() if k != 'completed_cycles'}
                  for r in result['runs']], indent=2))
