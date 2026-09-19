"""Verify the FF-off follow-up without editing the source exports."""
from pathlib import Path
import json, sys, hashlib
import numpy as np
import pandas as pd
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

ROOT=Path(__file__).resolve().parents[1]
OUT=Path(__file__).resolve().parent/'off_followup'
OUT.mkdir(exist_ok=True)
sys.path.insert(0,str(ROOT/'serial_monitor'))
from diagnostic import decode_diagnostic, DIAG_FIELDS
base=Path(r'D:\09_BrowserDownload\ChromeDownload')
paths=[base/'20260919_135817_b213d5 (2).csv',base/'20260919_135817_b213d5_diagnostic (2).csv']
n=pd.read_csv(paths[0]);d=pd.read_csv(paths[1])
for row in d.to_dict('records'):
    decoded=decode_diagnostic(row['wire_frame'])
    assert decoded is not None
    for key in DIAG_FIELDS:
        assert abs(decoded[key]-row[key])<1e-7,(row['diagnostic_index'],key)
d['start']=(d.receive_ms-d.task_elapsed_ms)%2**32
d['t']=d.task_elapsed_ms/1000
n['boot']=(n.t_ms.diff()<0).cumsum()
result=dict(sources=[dict(path=str(p),sha256=hashlib.sha256(p.read_bytes()).hexdigest()) for p in paths],
            verified_packets=len(d),runs={},windows={})
groups={}
def stats(q):
    e=q.tracking_error
    num=int(q.tracking_violations.iloc[-1]-q.tracking_violations.iloc[0])
    den=int(q.tracking_samples.iloc[-1]-q.tracking_samples.iloc[0])
    return dict(n=len(q),range_s=[float(q.t.iloc[0]),float(q.t.iloc[-1])],
        mean_mm=float(e.mean()),rms_mm=float(np.sqrt(np.mean(e**2))),
        min_mm=float(e.min()),max_mm=float(e.max()),max_abs_mm=float(e.abs().max()),
        over15_count=num,sample_count_increment=den,over15_fraction=num/den,
        angle_rms_deg=float(np.sqrt(np.mean(q.angle_err**2))),
        bias_range_deg=[float(q.bias_deg.min()),float(q.bias_deg.max())])
for name,start,boot in [('baseline',21379,6),('ff_05',11689,9),('ff_off',786271,9)]:
    q=d[d.start==start].copy().reset_index(drop=True)
    assert not q.tracking_samples.duplicated().any()
    groups[name]=q
    j=n[n.boot==boot].merge(q,on=['task_elapsed_ms','tracking_samples'],suffixes=('_normal','_diag'))
    j=j[(j.t_ms-j.capture_ms).abs()<=40]
    assert len(j)>100
    result['runs'][name]=dict(full=stats(q),matched_normal_rows=len(j),
        normal_end_s=float(j.t.max()),pre_out_range=[float(j.pre_out.min()),float(j.pre_out.max())],
        gains=j[['kp_used','kd_used','kff_used']].drop_duplicates().to_dict('records'),
        control_intervals=q.ctrl_dt.value_counts().to_dict(),firmware_dropped=int(q.firmware_dropped.max()),
        missing_updates=int((q.tracking_samples.diff()-1).clip(lower=0).sum()),
        value_clipped=int(q.value_clipped.sum()),
        full_controller_max=float(q.tracking_max_error.max()))
    # All three ordinary exports cover this interval. This is a sampled proxy,
    # not a count of every motor reversal or a mechanical vibration measurement.
    jm=j[(j.t>=12)&(j.t<32)].copy()
    signed=np.where(jm.motor_busy>0,np.where(jm.motor_dir>0,jm.motor_freq,-jm.motor_freq),0)
    seconds=float(jm.t.iloc[-1]-jm.t.iloc[0])
    result['runs'][name]['sampled_motor_12_32']=dict(n=len(jm),
        opposite_sign_pairs_per_s=float(np.sum(signed[1:]*signed[:-1]<0)/seconds),
        median_abs_frequency_change_hz=float(np.median(np.abs(np.diff(signed)))),
        stopped_fraction=float((jm.motor_busy==0).mean()))
    cycles=[]
    for cycle,g in q.groupby((q.t//4).astype(int)):
        if (cycle+1)*4<=52:
            cycles.append(dict(cycle=int(cycle),start_s=int(cycle*4),**stats(g)))
    pd.DataFrame(cycles).to_csv(OUT/f'{name}_cycles.csv',index=False)
for lo,hi in [(0,52),(12,32),(12,52),(40,52)]:
    result['windows'][f'{lo}_{hi}']={name:stats(q[(q.t>=lo)&(q.t<hi)]) for name,q in groups.items()}
off=groups['ff_off'];worst=off.loc[off.tracking_error.abs().idxmax()]
result['off_worst_time_s']=float(worst.t)
result['off_last_cycle_mean_mm']=float(n[(n.boot==9)&(n.t_ms>786271)&(n['mode']==5)&(n.phase==1)].cycle_mean_error.iloc[-1])
(OUT/'statistics.json').write_text(json.dumps(result,indent=2),encoding='utf-8')
print(json.dumps(result,indent=2))
plt.rcParams.update({'font.family':'Microsoft YaHei','axes.unicode_minus':False,'font.size':10})
fig,axs=plt.subplots(3,1,figsize=(12,9),sharex=True,layout='constrained')
for ax,(name,title,color) in zip(axs,[('baseline','最初基线（前馈关闭）','#6e7881'),('ff_05','前馈 0.5','#c34b3a'),('ff_off','本次关闭前馈','#2874b3')]):
    q=groups[name];q=q[q.t<52]
    ax.axhspan(-15,15,color='#eaf4e9')
    ax.plot(q.t,q.tracking_error,lw=.9,color=color,label=title)
    for v in [-15,15]:ax.axhline(v,ls='--',color='#ba5454',lw=.8)
    ax.axvline(12,color='#aaa',ls=':');ax.axvline(40,color='#aaa',ls=':')
    ax.set(ylabel='误差 / mm',ylim=(-40,55),xlim=(0,52));ax.legend();ax.grid(alpha=.2)
axs[-1].set_xlabel('任务时间 / s')
fig.suptitle('关闭角度前馈后的短记录对照：保留启动与全部超差点')
fig.savefig(OUT/'comparison.png',dpi=140);plt.close(fig)
