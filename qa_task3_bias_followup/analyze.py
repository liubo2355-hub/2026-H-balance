"""Snapshot the live monitor and evaluate complete cycles of its latest task run."""
from pathlib import Path
import json
import urllib.request
import numpy as np
import pandas as pd
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

OUT=Path(__file__).resolve().parent
BASE='http://127.0.0.1:8765'
def get(path):
    with urllib.request.urlopen(BASE+path,timeout=15) as response:
        return json.load(response)
config=get('/api/config')
capture=get('/api/frames?since=0')
(OUT/'capture.json').write_text(json.dumps({'fields':config['fields'],'capture':capture}),encoding='utf-8')
d=pd.DataFrame([r['v'] for r in capture['rows']],columns=config['fields'])
valid=(d['mode']==5)&(d.phase==1)&(d.pid_valid==1)&(d.tracking_samples>0)
d['run']=(valid&(~valid.shift(fill_value=False)|(d.task_elapsed_ms.diff()<0)|(d.tracking_samples.diff()<0))).cumsum()
s=d[valid&(d.run==d.loc[valid,'run'].iloc[-1])].drop_duplicates('tracking_samples').copy()
s['t']=s.task_elapsed_ms/1000
end=4*np.floor(s.t.iloc[-1]/4)
begin=max(40.,4*np.ceil(s.t.iloc[0]/4),end-120)
q=s[(s.t>=begin)&(s.t<end)].copy()
assert len(q)>=160, 'Need at least four complete post-warmup cycles'
t=q.t.to_numpy(); x=q.ball_pos.to_numpy(); e=q.tracking_error.to_numpy()
X=np.c_[np.ones(len(q)),np.sin(np.pi*t/2),np.cos(np.pi*t/2)]
b=np.linalg.lstsq(X,x,rcond=None)[0]
cycles=[]
for k,c in q.groupby((q.t//4).astype(int)):
    ce=c.tracking_error.to_numpy()
    cycles.append(dict(cycle=int(k),mean=float(ce.mean()),minimum=float(ce.min()),maximum=float(ce.max()),
                       bias=float(c.bias_deg.iloc[-1]),violations=int(np.sum(abs(ce)>15))))
# Remove separate cycle means before fitting repeatable phase error.
cycle_ids=(q.t//4).astype(int).to_numpy()
C=np.column_stack([cycle_ids==k for k in np.unique(cycle_ids)])
H=np.column_stack([f(np.pi*t*n/2) for n in (1,2,3) for f in (np.sin,np.cos)])
beta=np.linalg.lstsq(np.c_[C,H],e,rcond=None)[0]
summary=dict(session=capture['session']['id'],latest_run_rows=len(s),latest_run_range_s=[float(s.t.iloc[0]),float(s.t.iloc[-1])],
    evaluation_range_s=[float(begin),float(end)],evaluation_rows=len(q),cycles=cycles,
    mean_error_mm=float(e.mean()),rmse_mm=float(np.sqrt(np.mean(e**2))),
    error_min_mm=float(e.min()),error_max_mm=float(e.max()),abs_p95_mm=float(np.percentile(abs(e),95)),
    exceed15_fraction=float(np.mean(abs(e)>15)),
    mcu_exceed15_fraction=float((q.tracking_violations.iloc[-1]-q.tracking_violations.iloc[0])/(q.tracking_samples.iloc[-1]-q.tracking_samples.iloc[0])),
    fitted_center_mm=float(b[0]),fitted_amplitude_mm=float(np.hypot(b[1],b[2])),
    fitted_lag_ms=float(-np.arctan2(b[2],b[1])*2000/np.pi),
    residual_rms_mm=float(np.sqrt(np.mean((x-X@b)**2))),
    phase_harmonics_mm=beta[-6:].tolist(),
    bias_range_deg=[float(q.bias_deg.min()),float(q.bias_deg.max())],
    bias_blocked_fraction=float(q.bias_blocked.mean()),
    angle_error_rms_deg=float(np.sqrt(np.mean(q.angle_err**2))),
    data_age_max_ms=float(q.data_age.max()),saturated_samples=int(q.saturated.sum()),
    largest_errors=q.loc[q.tracking_error.abs().nlargest(8).index,['t','ball_pos','tracking_error','angle_err','bias_deg','cycle_mean_error']].to_dict('records'))
(OUT/'statistics.json').write_text(json.dumps(summary,ensure_ascii=False,indent=2),encoding='utf-8')
print(json.dumps(summary,ensure_ascii=False,indent=2))
plt.rcParams.update({'font.family':'Microsoft YaHei','axes.unicode_minus':False,'font.size':10})
fig,axs=plt.subplots(3,1,figsize=(13,9),layout='constrained')
axs[0].plot(s.t,s.tracking_error,color='#1769aa',lw=1)
axs[0].axhspan(-15,15,color='#e8f3e9')
for v in (-15,15):axs[0].axhline(v,color='#bd3333',ls='--',lw=1)
axs[0].set(title='慢速补偿生效后的最新一次运行：启动仍计入原始误差',xlabel='任务时间 / s',ylabel='跟踪误差 / mm')
axs[1].plot(s.t,s.bias_deg,color='#8a5a20',label='自适应角度补偿')
axs[1].set(xlabel='任务时间 / s',ylabel='角度补偿 / °');axs[1].legend()
axs[2].axhspan(-15,15,color='#e8f3e9')
axs[2].scatter(q.t%4,q.tracking_error,s=9,alpha=.3,color='#1769aa')
edges=np.arange(0,4.0001,.125)
means=[q.loc[(q.t%4>=a)&(q.t%4<z),'tracking_error'].mean() for a,z in zip(edges[:-1],edges[1:])]
axs[2].plot((edges[:-1]+edges[1:])/2,means,color='#0b3658',lw=2,label='相位平均误差')
for v in (-15,15):axs[2].axhline(v,color='#bd3333',ls='--',lw=1)
axs[2].set(title=f'第 {begin:.0f}～{end:.0f} s 完整周期叠加',xlabel='周期内时间 / s',ylabel='跟踪误差 / mm',xlim=(0,4));axs[2].legend()
for a in axs:a.grid(alpha=.2)
fig.savefig(OUT/'bias_followup.png',dpi=150)
plt.close(fig)
