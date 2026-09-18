from pathlib import Path
import re
import json
import argparse
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

ROOT = Path(__file__).resolve().parent
parser = argparse.ArgumentParser()
parser.add_argument('--source', type=Path, default=Path(r'C:\Users\Ivan\.codex\attachments\6ab56a57-6377-4d2e-baa5-a3050eb0b9af\pasted-text.txt'))
parser.add_argument('--output', type=Path, default=ROOT/'qa_task3_capture')
parser.add_argument('--error-limit', type=float, default=15.0)
args = parser.parse_args()
SOURCE = args.source
names = re.findall(r'\{"(\w+)", offsetof', (ROOT/'user_driver/uart.c').read_text(encoding='utf-8'))
rows, rejected = [], []
for number, line in enumerate(SOURCE.read_text(encoding='utf-8-sig').splitlines(), 1):
    if not line.strip():
        continue
    try:
        row = [float(v) for v in line.strip().rstrip(';').split(',')]
        if len(row) != len(names) or not np.isfinite(row).all():
            raise ValueError('field count/nonfinite')
        rows.append(row)
    except ValueError:
        rejected.append(number)
a = np.array(rows)
d = {name: a[:, i] for i, name in enumerate(names)}
t = d['task_elapsed_ms']/1000
x = d['ball_pos']
ref = 80*np.sin(np.pi*t/2)
error = d['tracking_error']
def stats(v):
    return dict(mean=float(np.mean(v)), rms=float(np.sqrt(np.mean(v*v))),
                abs_mean=float(np.mean(np.abs(v))), abs_p95=float(np.percentile(np.abs(v),95)),
                min=float(v.min()), max=float(v.max()))
dt = np.diff(d['t_ms'])
fit_cols = np.column_stack((np.ones(len(t)), np.sin(np.pi*t/2), np.cos(np.pi*t/2)))
fit = np.linalg.lstsq(fit_cols,x,rcond=None)[0]
delta_samples = np.diff(d['tracking_samples'])
delta_violations = np.diff(d['tracking_violations'])
summary = dict(rows=len(rows),fields=len(names),rejected=rejected,
    capture_span_s=float((d['t_ms'][-1]-d['t_ms'][0])/1000),
    task_time_s=[float(t[0]),float(t[-1])], error=stats(error),
    logged_violation_count=int((np.abs(error)>15).sum()),
    logged_violation_fraction=float(np.mean(np.abs(error)>15)),
    evaluation_limit_mm=args.error_limit,
    evaluation_exceed_count=int((np.abs(error)>args.error_limit).sum()),
    evaluation_exceed_fraction=float(np.mean(np.abs(error)>args.error_limit)),
    controller_sample_delta=int(delta_samples.sum()),
    controller_violation_delta=int(delta_violations.sum()),
    controller_violation_fraction=float(delta_violations.sum()/delta_samples.sum()),
    cumulative_max_error=[float(d['tracking_max_error'][0]),float(d['tracking_max_error'][-1])],
    position=stats(x), angle_error=stats(d['angle_err']),
    angle_range=[float(d['angle'].min()),float(d['angle'].max())],
    target_angle_range=[float(d['target_angle'].min()),float(d['target_angle'].max())],
    neutral_angle_inferred=stats(d['target_angle']+d['pid_out']),
    telemetry_dt_ms=stats(dt), data_age_ms=stats(d['data_age']),
    control_dt_ms=stats(d['ctrl_dt']),
    reference_error_consistency_max=float(np.max(np.abs((ref-x)-error))),
    sin_fit=dict(offset_mm=float(fit[0]), amplitude_mm=float(np.hypot(fit[1],fit[2])),
                 lag_ms=float(-np.arctan2(fit[2],fit[1])/(np.pi/2)*1000),
                 residual_rms_mm=float(np.sqrt(np.mean((x-fit_cols@fit)**2)))))
for name in ('mode','phase','active','vision_status','rx_timeout','saturated','kp_used','ki_used','kd_used','kff_used','motor_freq'):
    v,n = np.unique(d[name],return_counts=True)
    summary[name] = dict(zip(map(str,v),map(int,n)))
summary['cycles'] = []
for cycle in range(int(np.ceil(t[0]/4)),int(np.floor(t[-1]/4))):
    m = (t>=4*cycle)&(t<4*(cycle+1))
    b=np.linalg.lstsq(fit_cols[m],x[m],rcond=None)[0]
    summary['cycles'].append(dict(cycle=cycle, count=int(m.sum()),
        t_range=[4*cycle,4*(cycle+1)], min_mm=float(x[m].min()),max_mm=float(x[m].max()),
        rmse=float(np.sqrt(np.mean(error[m]**2))),max_abs_error=float(np.abs(error[m]).max()),
        violations=int((np.abs(error[m])>15).sum()),offset_mm=float(b[0]),
        amplitude_mm=float(np.hypot(b[1],b[2])),lag_ms=float(-np.arctan2(b[2],b[1])/(np.pi/2)*1000)))
summary['phase_bins'] = []
for phase in range(8):
    m=((t%4)>=phase*.5)&((t%4)<(phase+1)*.5)
    summary['phase_bins'].append(dict(phase_s=[phase*.5,(phase+1)*.5],count=int(m.sum()),
        error_mean=float(error[m].mean()),max_abs_error=float(np.abs(error[m]).max()),
        violations=int((np.abs(error[m])>15).sum())))
summary['largest_errors'] = [dict(task_s=float(t[i]),actual_mm=float(x[i]),
    target_mm=float(ref[i]),error_mm=float(error[i]),angle_error=float(d['angle_err'][i]))
    for i in np.argsort(np.abs(error))[-6:][::-1]]
out=args.output
out.mkdir(exist_ok=True)
(out/'statistics.json').write_text(json.dumps(summary,indent=2,ensure_ascii=False),encoding='utf-8')
print(json.dumps(summary,indent=2,ensure_ascii=False))
plt.rcParams.update({'font.family':'Microsoft YaHei','axes.unicode_minus':False,'font.size':10})
fig, axs=plt.subplots(3,1,figsize=(13,8),sharex=True,layout='constrained',gridspec_kw={'height_ratios':[2,1.3,1]})
relative=t-t[0]
axs[0].plot(relative,ref,color='#333333',ls='--',lw=1.7,label='目标位置（±80 mm，4 s 周期）')
axs[0].plot(relative,x,color='#1565c0',lw=1.8,label='实际位置')
axs[0].set_ylabel('位置 / mm'); axs[0].legend(loc='upper right',ncol=2)
axs[0].set_title(f'TASK 3 实测跟踪：本段约 {relative[-1]:.1f} 秒，取自运行第 {t[0]:.1f}～{t[-1]:.1f} 秒',loc='left',weight='bold')
limit = args.error_limit
axs[1].axhspan(-limit,limit,color='#e6f1e6')
axs[1].plot(relative,error,color='#1565c0',lw=1.4)
for bound in [-limit,limit]:axs[1].axhline(bound,color='#ba3333',ls='--',lw=1)
mask=np.abs(error)>limit
axs[1].scatter(relative[mask],error[mask],color='#ba3333',s=13,zorder=3,label=f'超过 ±{limit:g} mm')
axs[1].set_ylabel('跟踪误差 / mm');axs[1].legend(loc='upper right')
axs[2].plot(relative,d['angle_err'],color='#6655aa',lw=1.2,label='目标角度 − 编码器角度')
axs[2].axhline(0,color='#777777',lw=.7)
axs[2].set_ylabel('角度误差 / °');axs[2].set_xlabel('本段相对时间 / s');axs[2].legend(loc='upper right')
for ax in axs:ax.grid(alpha=.18);ax.set_xlim(relative[0],relative[-1])
fig.savefig(out/'task3_tracking.png',dpi=170)
plt.close(fig)
