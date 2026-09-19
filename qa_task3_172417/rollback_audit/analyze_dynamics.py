"""Offline comparison; no control firmware edits and no calibrated plant claim."""
from pathlib import Path
import json
import numpy as np
import pandas as pd

source = Path(r'D:\09_BrowserDownload\ChromeDownload\20260919_172417_9c43b6 (3).csv')
out = Path(__file__).resolve().parent
d = pd.read_csv(source)
active = (d['mode'] == 5) & (d.phase == 1)
d['run'] = (active & (~active.shift(fill_value=False) |
                       (d.task_elapsed_ms.diff() < 0))).cumsum()
x = d[active].copy()
x['t'] = x.task_elapsed_ms / 1000
results = []
for run in [4, 5, 6, 7, 8]:
    g = x[(x.run == run) & (x.t >= 12) & (x.t < 60)].copy()
    f = g[(g.new_data == 1) & (g.pid_valid == 1)]
    offset = f.p_out / f.kp_used - (
        80*np.sin(np.pi/2*(f.t + .110)) - f.ball_pos)
    dt = f.t.diff()
    rates = {'raw': f.pid_raw.diff()/dt,
             'p': 1.5*f.p_out.diff()/dt,
             'v': 1.5*f.d_out.diff()/dt,
             'ff': 1.5*f.ff_out.diff()/dt}
    result = dict(run=run, mean_angle=float(g.angle.mean()),
                  mean_error=float(g.tracking_error.mean()),
                  inferred_position_offset_mean=float(offset.mean()),
                  sampled_rate_rms={k: float(np.sqrt(np.mean(v*v)))
                                    for k, v in rates.items()}, fits=[])
    # Differentiation is approximate and amplifies measurement errors.
    # Fit a = B*theta + c + D*v, excluding end positions; vary smoothing.
    t = g.t.to_numpy()
    ti = np.arange(t.min(), t.max(), .1)
    pos = np.interp(ti, t, g.ball_pos)
    angle = np.interp(ti, t, g.angle)
    for n in [5, 9]:
        h = n//2
        a, y = [], []
        for i in range(h, len(ti)-h):
            if abs(pos[i]) > 85:
                continue
            times = ti[i-h:i+h+1] - ti[i]
            co = np.polyfit(times, pos[i-h:i+h+1], 3)
            theta = np.polyfit(times, angle[i-h:i+h+1], 2)[-1]
            a.append([theta, 1, co[-2]])
            y.append(2*co[-3])
        a, y = np.array(a), np.array(y)
        coef = np.linalg.lstsq(a, y, rcond=None)[0]
        result['fits'].append(dict(points=n, coefficients=coef.tolist(),
            effective_zero_deg=float(-coef[1]/coef[0]),
            residual_rms=float(np.sqrt(np.mean((y-a@coef)**2)))))
    results.append(result)
(out/'dynamics.json').write_text(json.dumps(
    {'source': str(source), 'runs': results,
     'limits': '10 Hz closed-loop observations; fits are not neutral-angle calibration or causal identification.'},
    indent=2), encoding='utf8')
event = x[(x.run == 8) & (x.t >= 52.7) & (x.t <= 54.3)].copy()
event['unlimited_target_angle'] = 39.2 - event.pid_raw
event.to_csv(out/'rollback_negative_peak.csv', index=False)
print('Saved dynamics.json and rollback_negative_peak.csv')

try:
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
except ImportError:
    print('Plot skipped: matplotlib unavailable')
else:
    fig, ax = plt.subplots(3, 1, figsize=(10, 8), sharex=True)
    ax[0].plot(event.t, event.ball_pos, 'o-', label='Measured position')
    ax[0].plot(event.t, 80*np.sin(np.pi/2*event.t), label='Scoring reference')
    ax[0].set_ylabel('Position (mm)')
    ax[1].plot(event.t, event.profile_velocity, 'o-', label='Estimated velocity')
    ax[1].plot(event.t, 80*np.pi/2*np.cos(np.pi/2*(event.t+.110)),
               label='Control reference velocity (+110 ms)')
    ax[1].set_ylabel('Velocity (mm/s)')
    for col, label in [('unlimited_target_angle','Requested before limiting'),
                       ('target_angle','Limited target'), ('angle','Encoder')]:
        ax[2].plot(event.t, event[col], 'o-', label=label)
    ax[2].set_ylabel('Motor angle (deg)')
    ax[2].set_xlabel('Task time (s)')
    for a in ax:
        a.legend(loc='best'); a.grid(alpha=.25)
    fig.suptitle('Rollback run: return slowdown and negative error peak\n'
                 'Ordinary telemetry (~10 Hz); line segments do not resolve intermediate control updates')
    fig.tight_layout()
    fig.savefig(out/'rollback_negative_peak.png', dpi=160)
