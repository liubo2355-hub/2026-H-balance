"""Read-only analysis of the user-provided CSV; no firmware changes."""
from pathlib import Path
import json
import numpy as np
import pandas as pd
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

SOURCE = Path(r'd:\09_BrowserDownload\ChromeDownload\20260919_070125_b6f632.csv')
OUT = Path(__file__).resolve().parent
d = pd.read_csv(SOURCE)
valid = (d['mode'] == 5) & (d.phase == 1)
starts = valid & (~valid.shift(fill_value=False) | (d.task_elapsed_ms.diff() < 0) | (d.t_ms.diff() < 0))
d['run'] = starts.cumsum()

def metrics(q):
    t = q.task_elapsed_ms.to_numpy()/1000
    x = q.ball_pos.to_numpy()
    e = q.tracking_error.to_numpy()
    X = np.column_stack((np.ones(len(t)), np.sin(np.pi*t/2), np.cos(np.pi*t/2)))
    b = np.linalg.lstsq(X, x, rcond=None)[0]
    return dict(rows=len(q), mean_error_mm=float(e.mean()), rmse_mm=float(np.sqrt(np.mean(e**2))),
                error_min_mm=float(e.min()), error_max_mm=float(e.max()), max_abs_error_mm=float(np.max(abs(e))),
                abs_p95_mm=float(np.percentile(abs(e),95)), logged_exceed15_fraction=float(np.mean(abs(e)>15)),
                position_min_mm=float(x.min()), position_max_mm=float(x.max()),
                fitted_offset_mm=float(b[0]), fitted_amplitude_mm=float(np.hypot(b[1],b[2])),
                fitted_lag_ms=float(-np.arctan2(b[2],b[1])*2000/np.pi),
                residual_rms_mm=float(np.sqrt(np.mean((x-X@b)**2))))

runs=[]
for k,s in d[valid].groupby('run'):
    t=s.task_elapsed_ms/1000
    steady=s[t>=4]
    complete=s[(t>=8)&(t<4*np.floor(t.iloc[-1]/4))]
    tc=complete.task_elapsed_ms.to_numpy()/1000
    X=np.column_stack((np.ones(len(tc)),np.sin(np.pi*tc/2),np.cos(np.pi*tc/2)))
    bf=np.linalg.lstsq(X,complete.ff_out,rcond=None)[0]
    lead=np.arctan2(-bf[2],-bf[1])*2/np.pi
    offset=np.linalg.lstsq(X,complete.p_out/complete.kp_used+complete.ball_pos-80*np.sin(np.pi*(tc+lead)/2),rcond=None)[0][0]
    runs.append(dict(run=int(k),csv_rows=[int(s.index[0])+2,int(s.index[-1])+2],
        kp=float(s.kp_used.iloc[0]),kv=float(s.kd_used.iloc[0]),ka=float(s.kff_used.iloc[0]),
        duration_s=float(t.iloc[-1]),inferred_phase_lead_ms=float(lead*1000),
        inferred_control_offset_mm=float(offset),
        controller_max_error_mm=float(s.tracking_max_error.iloc[-1]),
        controller_samples=int(s.tracking_samples.iloc[-1]),controller_violations=int(s.tracking_violations.iloc[-1]),
        startup=metrics(s[t<4]),steady=metrics(steady),complete_cycles_from_8s=metrics(complete)))

s=d[valid & (d.run==runs[-1]['run'])].copy()
s['t']=s.task_elapsed_ms/1000
q=s[s.t>=4]
e=q.tracking_error.to_numpy()
best_shift=float((e.max()+e.min())/2)
summary=dict(source=str(SOURCE),total_rows=len(d),runs=runs,
    interpretation='Steady denotes t>=4 s for diagnosis only; startup remains part of full-run compliance. CSV is ~10 Hz; MCU counters include unlogged controller updates. Lead/offset are inferred, not recorded settings.',
    latest_constant_shift_diagnostic=dict(best_shift_mm=best_shift,best_possible_max_mm=float(np.ptp(e)/2),
        note='Arithmetic translation of recorded positions only, not a prediction of a firmware parameter change.'),
    latest_reference_consistency_max_mm=float(np.max(abs(80*np.sin(np.pi*s.t/2)-s.ball_pos-s.tracking_error))))
(OUT/'statistics.json').write_text(json.dumps(summary,ensure_ascii=False,indent=2),encoding='utf-8')

plt.rcParams.update({'font.family':'Microsoft YaHei','axes.unicode_minus':False,'font.size':10})
fig,ax=plt.subplots(2,2,figsize=(14,8),layout='constrained')
fig.suptitle('TASK 3：最后一次运行（Kp=0.10，Kv=0.10，Ka=0.012）',fontsize=16,weight='bold')
a=ax[0,0]
a.plot(s.t,80*np.sin(np.pi*s.t/2),color='#64748b',lw=1,label='评分目标')
a.plot(s.t,s.ball_pos,color='#1769aa',lw=1,label='实测位置')
a.set(title='完整运行：启动与稳定运行分开诊断',xlabel='任务时间 / s',ylabel='位置 / mm')
a.legend(ncol=2)
a=ax[1,0]
a.axhspan(-15,15,color='#e8f3e9')
a.plot(s.t,s.tracking_error,color='#1769aa',lw=1)
a.scatter(s.loc[s.tracking_error.abs()>15,'t'],s.loc[s.tracking_error.abs()>15,'tracking_error'],s=5,color='#c43b3b')
a.axhline(15,color='#c43b3b',ls='--',lw=1);a.axhline(-15,color='#c43b3b',ls='--',lw=1)
a.set(title='MCU 全程最大误差 49.09 mm；4 s 后 CSV 最大 23.48 mm',xlabel='任务时间 / s',ylabel='目标 − 实测 / mm')
a=ax[0,1]
z=s[s.t<4]
a.plot(z.t,80*np.sin(np.pi*z.t/2),color='#64748b',ls='--',label='评分目标')
a.plot(z.t,z.ball_pos,color='#1769aa',label='实测位置')
a.set(title='首周期：前约 0.3 s 位置基本不动',xlabel='任务时间 / s',ylabel='位置 / mm')
a.legend(ncol=2)
a=ax[1,1]
a.axhspan(-15,15,color='#e8f3e9')
a.scatter(q.t%4,q.tracking_error,color='#1769aa',s=7,alpha=.3)
bins=np.arange(0,4.0001,.125)
means=[q.loc[(q.t%4>=lo)&(q.t%4<hi),'tracking_error'].mean() for lo,hi in zip(bins[:-1],bins[1:])]
a.plot((bins[:-1]+bins[1:])/2,means,color='#0b3658',lw=2,label='各相位平均误差')
a.axhline(15,color='#c43b3b',ls='--',lw=1);a.axhline(-15,color='#c43b3b',ls='--',lw=1)
a.set(title='4 s 后按周期叠加：负端返回中心时误差最大',xlabel='周期内时间 / s',ylabel='目标 − 实测 / mm',xlim=(0,4))
a.legend()
for a in ax.flat:a.grid(alpha=.18)
fig.savefig(OUT/'task3_diagnosis.png',dpi=160)
plt.close(fig)
print(json.dumps({'latest':runs[-1],'constant_shift':summary['latest_constant_shift_diagnostic'],'consistency':summary['latest_reference_consistency_max_mm']},ensure_ascii=False,indent=2))
