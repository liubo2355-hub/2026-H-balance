"""Compare the appended 8.2 mm trial against the previous 5.2 mm trial."""
from pathlib import Path
import json
import numpy as np
import pandas as pd
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

OUT = Path(__file__).resolve().parent
SOURCE = Path(r'D:\09_BrowserDownload\ChromeDownload\20260919_070125_b6f632 (1).csv')
d = pd.read_csv(SOURCE)
old = pd.read_csv(SOURCE.with_name('20260919_070125_b6f632.csv'))
assert d.iloc[:len(old)].equals(old), 'Source prefix changed'
valid = (d['mode'] == 5) & (d.phase == 1)
d['run'] = (valid & (~valid.shift(fill_value=False) | (d.task_elapsed_ms.diff()<0) | (d.t_ms.diff()<0))).cumsum()
runs = {}
summary = {'source':str(SOURCE),'old_rows':len(old),'new_rows':len(d),'old_prefix_identical':True,'runs':{}}
for k in (8,9):
    s=d[valid & (d.run==k) & (d.tracking_samples>0) & (d.pid_valid==1)].copy()
    s['t']=s.task_elapsed_ms/1000
    runs[k]=s
    q=s[(s.t>=8)&(s.t<68)]
    t=q.t.to_numpy(); e=q.tracking_error.to_numpy()
    X=np.c_[np.ones(len(q)),np.sin(np.pi*t/2),np.cos(np.pi*t/2)]
    b=np.linalg.lstsq(X,q.ball_pos,rcond=None)[0]
    f=np.linalg.lstsq(X,q.ff_out,rcond=None)[0]
    lead=np.arctan2(-f[2],-f[1])*2/np.pi
    offset=np.linalg.lstsq(X,q.p_out/q.kp_used+q.ball_pos-80*np.sin(np.pi*(t+lead)/2),rcond=None)[0][0]
    summary['runs'][k]={
        'duration_s':float(s.t.iloc[-1]),'comparison_window_s':[8,68],'comparison_rows':len(q),
        'kp':float(q.kp_used.iloc[0]),'kv':float(q.kd_used.iloc[0]),'ka':float(q.kff_used.iloc[0]),
        'inferred_lead_ms':float(lead*1000),'inferred_offset_mm':float(offset),
        'mean_error_mm':float(e.mean()),'rmse_mm':float(np.sqrt(np.mean(e**2))),
        'min_error_mm':float(e.min()),'max_error_mm':float(e.max()),'max_abs_error_mm':float(np.max(abs(e))),
        'csv_exceed15_fraction':float(np.mean(abs(e)>15)),
        'mcu_exceed15_fraction_between_window_endpoints':float((q.tracking_violations.iloc[-1]-q.tracking_violations.iloc[0])/(q.tracking_samples.iloc[-1]-q.tracking_samples.iloc[0])),
        'fitted_center_mm':float(b[0]),'fitted_amplitude_mm':float(np.hypot(b[1],b[2])),
        'fitted_lag_ms':float(-np.arctan2(b[2],b[1])*2000/np.pi),
        'full_run_mcu_max_error_mm':float(s.tracking_max_error.iloc[-1]),
        'after4s_csv_max_error_mm':float(s.loc[s.t>=4,'tracking_error'].abs().max()),
        'reference_consistency_max_mm':float(np.max(abs(80*np.sin(np.pi*s.t/2)-s.ball_pos-s.tracking_error)))}
(OUT/'statistics.json').write_text(json.dumps(summary,ensure_ascii=False,indent=2),encoding='utf-8')
plt.rcParams.update({'font.family':'Microsoft YaHei','axes.unicode_minus':False,'font.size':10})
fig,ax=plt.subplots(2,2,figsize=(14,8),layout='constrained')
fig.suptitle('TASK 3：位置补偿 5.2 → 8.2 mm 的实测对比',fontsize=16,weight='bold')
s=runs[9]
a=ax[0,0]
a.plot(s.t,80*np.sin(np.pi*s.t/2),color='#64748b',ls='--',label='评分目标')
a.plot(s.t,s.ball_pos,color='#1769aa',label='新试调实测')
a.set(title='新运行约 70.7 s：仍整体偏负',xlabel='任务时间 / s',ylabel='位置 / mm')
a.legend(ncol=2)
a=ax[1,0]
a.axhspan(-15,15,color='#e8f3e9')
a.plot(s.t,s.tracking_error,color='#1769aa',lw=1)
for bound in (-15,15):a.axhline(bound,color='#bb3333',ls='--',lw=1)
a.set(title='第 7.77 s 再次出现 45.84 mm 误差',xlabel='任务时间 / s',ylabel='目标 − 实测 / mm')
a=ax[0,1]
z=s[(s.t>=6)&(s.t<=9)]
a.plot(z.t,80*np.sin(np.pi*z.t/2),color='#64748b',ls='--',label='评分目标')
a.plot(z.t,z.ball_pos,color='#1769aa',marker='.',label='实测位置')
a.set(title='负端返回时，测量位置在 −88 mm 附近短暂停滞',xlabel='任务时间 / s',ylabel='位置 / mm')
a.legend(ncol=2)
a=ax[1,1]
a.axhspan(-15,15,color='#e8f3e9')
for k,color,label in [(8,'#d07827','原 5.2 mm'),(9,'#1769aa','新 8.2 mm')]:
    q=runs[k];q=q[(q.t>=8)&(q.t<68)]
    edges=np.arange(0,4.0001,.125)
    means=[q.loc[(q.t%4>=lo)&(q.t%4<hi),'tracking_error'].mean() for lo,hi in zip(edges[:-1],edges[1:])]
    a.plot((edges[:-1]+edges[1:])/2,means,color=color,lw=2,label=label)
for bound in (-15,15):a.axhline(bound,color='#bb3333',ls='--',lw=1)
a.set(title='同取第 8～68 s：各相位平均误差',xlabel='周期内时间 / s',ylabel='目标 − 实测 / mm',xlim=(0,4))
a.legend(ncol=2)
for a in ax.flat:a.grid(alpha=.18)
fig.savefig(OUT/'comparison.png',dpi=150)
plt.close(fig)
print(json.dumps(summary,ensure_ascii=False,indent=2))
