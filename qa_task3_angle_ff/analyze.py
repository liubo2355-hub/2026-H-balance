"""Compare immutable paired exports, splitting MCU boots and task starts."""
from pathlib import Path
import sys, json, hashlib
import numpy as np
import pandas as pd
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

ROOT=Path(__file__).resolve().parents[1]
OUT=Path(__file__).resolve().parent
sys.path.insert(0,str(ROOT/'serial_monitor'))
from diagnostic import decode_diagnostic, DIAG_FIELDS
base=Path(r'D:\09_BrowserDownload\ChromeDownload')
paths=[base/'20260919_135817_b213d5 (1).csv',base/'20260919_135817_b213d5_diagnostic (1).csv']
n=pd.read_csv(paths[0]);d=pd.read_csv(paths[1])
for row in d.to_dict('records'):
    decoded=decode_diagnostic(row['wire_frame'])
    assert decoded is not None
    for key in DIAG_FIELDS:
        assert abs(decoded[key]-row[key])<1e-7,(row['diagnostic_index'],key)
d['start']=(d.receive_ms-d.task_elapsed_ms)%2**32
d['t']=d.task_elapsed_ms/1000
n['boot']=(n.t_ms.diff()<0).cumsum()
old=d[d.start==21379].copy().reset_index(drop=True)
new=d[d.start==11689].copy().reset_index(drop=True)
assert len(old)==7306 and len(new)==5314
prior=pd.read_csv(base/'20260919_135817_b213d5_diagnostic.csv')
assert old.wire_frame.tolist()==prior.wire_frame.tolist(), 'Baseline must match prior export'

def stats(q):
    e=q.tracking_error
    den=int(q.tracking_samples.iloc[-1]-q.tracking_samples.iloc[0])
    num=int(q.tracking_violations.iloc[-1]-q.tracking_violations.iloc[0])
    return dict(n=len(q),actual_range_s=[float(q.t.iloc[0]),float(q.t.iloc[-1])],
        mean_mm=float(e.mean()),rms_mm=float(np.sqrt(np.mean(e**2))),
        min_mm=float(e.min()),max_mm=float(e.max()),max_abs_mm=float(e.abs().max()),
        over15_rounded_fraction=float((e.abs()>15).mean()),
        controller_count_numerator=num,controller_count_denominator=den,
        controller_over15_fraction=num/den,angle_rms_deg=float(np.sqrt(np.mean(q.angle_err**2))),
        command_limited_fraction=float(q.command_limited.mean()),
        bias_min=float(q.bias_deg.min()),bias_max=float(q.bias_deg.max()))

def quantify(q):
    return {str(k):float(v) for k,v in q.quantile([0,.5,.95,.99,1]).items()}

result=dict(sources=[dict(path=str(p),sha256=hashlib.sha256(p.read_bytes()).hexdigest()) for p in paths],
    verified_packets=len(d),baseline_identical_to_previous=True,runs={},windows={})
matches={}
for label,q,boot in [('before',old,6),('angle_ff',new,9)]:
    assert not q.tracking_samples.duplicated().any()
    q['dt']=q.capture_ms.diff()/1000
    q['contiguous']=q.tracking_samples.diff()==1
    q['target_rate']=q.target_angle.diff()/q.dt
    q['motor_rate']=q.angle.diff()/q.dt
    q['estimated_ff_deg']=(q.target_rate.clip(-70,70)*.5/.117/160) if label=='angle_ff' else 0
    joined=n[n.boot==boot].merge(q,on=['task_elapsed_ms','tracking_samples'],suffixes=('_normal','_diag'))
    joined=joined[(joined.t_ms-joined.capture_ms).abs()<=40]
    matches[label]=joined
    contiguous=joined[joined.contiguous & (joined.new_data>0)]
    result['runs'][label]=dict(full=stats(q),
        end_s=float(q.t.iloc[-1]),full_controller_max_mm=float(q.tracking_max_error.max()),
        ctrl_dt=quantify(q.ctrl_dt),capture_interval_ms=quantify(q.capture_ms.diff()),
        effective_hz=float((q.tracking_samples.iloc[-1]-q.tracking_samples.iloc[0])/(q.t.iloc[-1]-q.t.iloc[0])),
        missing_updates=int((q.tracking_samples.diff()-1).clip(lower=0).sum()),
        firmware_dropped=int(q.firmware_dropped.max()),value_clipped=int(q.value_clipped.sum()),
        matched_normal_rows=len(joined),gains=joined[['kp_used','kd_used','kff_used']].drop_duplicates().to_dict('records'),
        pre_out_range=[float(joined.pre_out.min()),float(joined.pre_out.max())],
        ff_estimation_fresh_only_absolute_error_deg=quantify((contiguous.pre_out-contiguous.estimated_ff_deg).abs()))
    # Ramp selection depends on target speed alone, not measured error (avoid selection bias).
    ramp=q[(q.t>=40)&(q.t<104)&q.contiguous&q.dt.between(.019,.041)].copy()
    mask=ramp.target_rate.abs().between(55,85)
    mask=mask&mask.shift(1,fill_value=False)&mask.shift(2,fill_value=False)&mask.shift(3,fill_value=False)
    mask=mask&(np.sign(ramp.target_rate)==np.sign(ramp.target_rate.shift(1)))
    sel=ramp[mask]
    result['runs'][label]['target_only_ramp']=dict(n=len(sel),
        abs_error_median_deg=float(sel.angle_err.abs().median()),
        abs_target_rate_median=float(sel.target_rate.abs().median()),
        abs_motor_rate_median=float(sel.motor_rate.abs().median()))
    j=joined[(joined.t>=40)&(joined.t<104)].copy()
    signed=np.where(j.motor_busy>0,np.where(j.motor_dir>0,j.motor_freq,-j.motor_freq),0)
    duration=float(j.t.iloc[-1]-j.t.iloc[0])
    result['runs'][label]['sampled_motor']=dict(n=len(j),
        frequency_changes_per_s=float(np.count_nonzero(np.diff(signed))/duration),
        opposite_sign_adjacent_pairs_per_s=float(np.sum(signed[1:]*signed[:-1]<0)/duration),
        adjacent_signed_frequency_change_hz=quantify(pd.Series(np.abs(np.diff(signed)))),
        motor_stopped_fraction=float((j.motor_busy==0).mean()),
        pre_out_sign_flips_per_s=float(((j.pre_out*j.pre_out.shift(1))<0).sum()/duration))
    q['cycle']=(q.t//4).astype(int)
    cycles=[]
    for idx,s in q.groupby('cycle'):
        if idx*4>=40 and (idx+1)*4<=116:
            cycles.append(dict(cycle=int(idx),start_s=int(idx*4),**stats(s)))
    pd.DataFrame(cycles).to_csv(OUT/f'{label}_cycles.csv',index=False)
for lo,hi in [(0,104),(40,104),(40,116),(80,104),(100,116)]:
    result['windows'][f'{lo}_{hi}']={label:stats(q[(q.t>=lo)&(q.t<hi)]) for label,q in [('before',old),('angle_ff',new)]}

# Pick a short interval with the most sign changes in the logged actuator command.
j=matches['angle_ff'].copy()
j=j[(j.t>=40)&(j.t<104)]
signed=np.where(j.motor_busy>0,np.where(j.motor_dir>0,j.motor_freq,-j.motor_freq),0)
j['signed_hz']=signed
j['switch']=(j.signed_hz*j.signed_hz.shift(1))<0
window=j.groupby((j.t//2).astype(int)).switch.sum().idxmax()*2
detail=new[(new.t>=window)&(new.t<window+2)].copy()
detail.to_csv(OUT/'jitter_detail.csv',index=False)
jn=j[(j.t>=window)&(j.t<window+2)]
result['jitter_window_s']=[int(window),int(window+2)]
result['jitter_normal_points']=jn[['t','pre_out','angle_err_normal','signed_hz','new_data','tracking_error_normal']].to_dict('records')
(OUT/'statistics.json').write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf-8')
print(json.dumps({k:v for k,v in result.items() if k not in ['sources','jitter_normal_points']},indent=2))
print(jn[['t','pre_out','angle_err_normal','signed_hz','new_data']].to_string(index=False))

plt.rcParams.update({'font.family':'Microsoft YaHei','axes.unicode_minus':False,'font.size':10})
fig,axs=plt.subplots(3,1,figsize=(12,9),layout='constrained')
for label,q,color,title in [('before',old,'#3067bf','前馈关闭'),('angle_ff',new,'#ca5a38','前馈 0.5')]:
    s=q[(q.t>=40)&(q.t<116)]
    ax=axs[0 if label=='before' else 1]
    ax.axhspan(-15,15,color='#edf5ed')
    ax.plot(s.t,s.tracking_error,lw=.9,color=color,label=title)
    for v in [-15,15]:ax.axhline(v,ls='--',color='#a95151',lw=.8)
    ax.set(ylabel='跟踪误差 / mm',ylim=(-40,40),xlim=(40,116))
    ax.legend();ax.grid(alpha=.2)
    cycles=pd.read_csv(OUT/f'{label}_cycles.csv')
    axs[2].plot(cycles.start_s,cycles.max_abs_mm,'o-',label=title,color=color,ms=3)
axs[2].axhline(15,ls='--',color='#a95151')
axs[2].set(xlabel='任务时间 / s',ylabel='每周期最大绝对误差 / mm')
axs[2].legend();axs[2].grid(alpha=.2)
fig.suptitle('TASK 3 角速度前馈对比：全部诊断点，未按误差筛选')
fig.savefig(OUT/'comparison.png',dpi=140);plt.close(fig)

fig,axs=plt.subplots(3,1,figsize=(11,9),layout='constrained',sharex=True)
axs[0].plot(detail.t,detail.target_angle,'.-',label='目标角度')
axs[0].plot(detail.t,detail.angle,'.-',label='实测角度')
axs[0].set_ylabel('角度 / °')
axs[1].plot(jn.t,jn.angle_err_normal,'o-',label='实际角误差（普通日志）')
axs[1].plot(jn.t,jn.pre_out,'o-',label='前馈等效角度（普通日志）')
axs[1].axhline(0,color='#999999',lw=.6);axs[1].set_ylabel('角度 / °')
axs[2].step(jn.t,jn.signed_hz,where='post',label='有符号电机频率（约 10 Hz 采样）')
axs[2].axhline(0,color='#999999',lw=.6)
axs[2].set(xlabel='任务时间 / s',ylabel='指令频率 / Hz')
for a in axs:a.grid(alpha=.2);a.legend()
fig.suptitle('抖动片段：相邻记录中的频率及方向变化（非完整电机脉冲记录）')
fig.savefig(OUT/'jitter.png',dpi=140);plt.close(fig)
