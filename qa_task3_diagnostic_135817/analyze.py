"""Analyze immutable paired diagnostic/regular exports; never infer unrecorded samples."""
from pathlib import Path
import hashlib
import json
import sys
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
normal_path=base/'20260919_135817_b213d5.csv'
diag_path=base/'20260919_135817_b213d5_diagnostic.csv'
n=pd.read_csv(normal_path);d=pd.read_csv(diag_path)
for row in d.to_dict('records'):
    decoded=decode_diagnostic(row['wire_frame'])
    for key in DIAG_FIELDS:
        assert np.isclose(decoded[key],row[key],rtol=0,atol=1e-7),(row['diagnostic_index'],key)
d['start']=(d.receive_ms-d.task_elapsed_ms)%2**32
assert d.start.nunique()==1, 'Split different task starts before analysis'
d['t']=d.task_elapsed_ms/1000
assert not d.tracking_samples.duplicated().any()
end=4*np.floor(d.t.iloc[-1]/4)
q=d[(d.t>=40)&(d.t<end)].copy()
matched=n.merge(d,on=['task_elapsed_ms','tracking_samples'],suffixes=('_normal','_diag'))
matched=matched[(matched.t_ms-matched.capture_ms).abs()<=40]
assert len(matched)>100
def summary(s):
    e=s.tracking_error
    return dict(n=len(s),range_s=[float(s.t.iloc[0]),float(s.t.iloc[-1])],
        mean_mm=float(e.mean()),rms_mm=float(np.sqrt(np.mean(e**2))),
        min_mm=float(e.min()),max_mm=float(e.max()),max_abs_mm=float(e.abs().max()),
        over15_fraction_from_rounded_values=float((e.abs()>15).mean()),
        controller_over15_fraction=float((s.tracking_violations.iloc[-1]-s.tracking_violations.iloc[0])/
            (s.tracking_samples.iloc[-1]-s.tracking_samples.iloc[0])),
        command_limited_fraction=float(s.command_limited.mean()),
        angle_error_rms_deg=float(np.sqrt(np.mean(s.angle_err**2))),
        bias_range_deg=[float(s.bias_deg.min()),float(s.bias_deg.max())])
def quantiles(s):return {str(k):float(v) for k,v in s.quantile([0,.5,.95,.99,1]).items()}
gaps=d.loc[d.tracking_samples.diff()>1,['t','tracking_samples','firmware_dropped','camera_sequence']]
timing=dict(control_ms=quantiles(d.ctrl_dt),receive_age_ms=quantiles(d.measurement_age_ms),
    receive_interval_ms=quantiles(d.receive_ms.diff()),camera_interval_ms=quantiles(d.camera_ms.diff()),
    receive_minus_camera_interval_ms=quantiles(d.receive_ms.diff()-d.camera_ms.diff()),
    received_diagnostic_hz=float((len(d)-1)/(d.t.iloc[-1]-d.t.iloc[0])),
    effective_control_sample_hz=float((d.tracking_samples.iloc[-1]-d.tracking_samples.iloc[0])/(d.t.iloc[-1]-d.t.iloc[0])))
d['dt']=d.capture_ms.diff()/1000
d['target_rate']=d.target_angle.diff()/d.dt;d['motor_rate']=d.angle.diff()/d.dt
r=d[(d.t>=40)&(d.t<end)&(d.tracking_samples.diff()==1)&(d.dt<=.06)].copy()
mask=r.target_rate.abs().between(55,85)&(r.target_rate*r.angle_err>0)&r.angle_err.abs().between(1.5,5)
steady=r[mask&mask.shift(1,fill_value=False)&mask.shift(2,fill_value=False)&mask.shift(3,fill_value=False)]
ramp=dict(n=len(steady),median_abs_target_deg_s=float(steady.target_rate.abs().median()),
    median_abs_actual_deg_s=float(steady.motor_rate.abs().median()),
    median_abs_error_deg=float(steady.angle_err.abs().median()),
    actual_rate_over_error_median_per_s=float((steady.motor_rate/steady.angle_err).median()),
    nominal_inner_gain_per_s=.117*160,nominal_ramp_error_deg_at70=70/(.117*160))
worst=float(q.loc[q.tracking_error.abs().idxmax(),'t'])
detail=d[(d.t>=worst-.55)&(d.t<=worst+.4)].copy()
detail.to_csv(OUT/'peak_detail.csv',index=False)
fits={}
X=np.c_[np.ones(len(q)),np.sin(np.pi*q.t/2),np.cos(np.pi*q.t/2)]
for name in ['ball_pos','ball_vel','profile_velocity']:
    b=np.linalg.lstsq(X,q[name],rcond=None)[0]
    fits[name]=dict(mean=float(b[0]),amplitude=float(np.hypot(b[1],b[2])),phase_rad=float(np.arctan2(b[2],b[1])))
position_derivative_phase=fits['ball_pos']['phase_rad']+np.pi/2
for name in ['ball_vel','profile_velocity']:
    fits[name]['fundamental_lag_vs_position_derivative_ms']=(position_derivative_phase-fits[name]['phase_rad'])*2000/np.pi
result=dict(sources=[dict(path=str(p),sha256=hashlib.sha256(p.read_bytes()).hexdigest()) for p in [normal_path,diag_path]],
    verified_crc_packets=len(d),value_clipped=int(d.value_clipped.sum()),
    firmware_dropped=int(d.firmware_dropped.max()),missing_updates=int((d.tracking_samples.diff()-1).clip(lower=0).sum()),
    gap_locations=gaps.to_dict('records'),matched_normal_frames=len(matched),
    matched_gains=matched[['kp_used','kd_used','kff_used']].drop_duplicates().to_dict('records'),
    full_run=summary(d),post40_window=summary(q),timing=timing,ramp=ramp,fundamental_fits=fits,
    worst_post40_time_s=worst)
(OUT/'statistics.json').write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf-8')
print(json.dumps({k:v for k,v in result.items() if k not in ['sources','gap_locations']},ensure_ascii=False,indent=2))
plt.rcParams.update({'font.family':'Microsoft YaHei','axes.unicode_minus':False,'font.size':10})
fig,axs=plt.subplots(4,1,figsize=(12,11),layout='constrained',sharex=True)
axs[0].plot(detail.t,detail.reference_position,'--',label='题设目标')
axs[0].plot(detail.t,detail.ball_pos,'.-',label='视觉位置');axs[0].set_ylabel('位置 / mm')
axs[1].plot(detail.t,detail.reference_velocity,'--',label='题设速度')
axs[1].plot(detail.t,detail.ball_vel,label='K230 球速')
axs[1].plot(detail.t,detail.profile_velocity,'.-',label='控制器估计球速');axs[1].set_ylabel('球速 / mm/s')
axs[2].plot(detail.t,39.2-detail.pid_raw,'--',label='限幅限速前角度要求')
axs[2].plot(detail.t,detail.target_angle,label='执行目标角度')
axs[2].plot(detail.t,detail.angle,label='编码器实际角度');axs[2].set_ylabel('电机角度 / °')
axs[3].axhspan(-15,15,color='#e8f3e9');axs[3].plot(detail.t,detail.tracking_error,'.-',label='原始跟踪误差')
for limit in [-15,15]:axs[3].axhline(limit,color='#c34b55',ls='--')
axs[3].set(xlabel='任务时间 / s',ylabel='误差 / mm')
for a in axs:a.grid(alpha=.2);a.legend(loc='best');a.axvline(worst,color='#aaaaaa',lw=.8)
fig.suptitle('每帧诊断：正端回程尖峰（Kv=0.10；无数据平滑或超差剔除）')
fig.savefig(OUT/'peak_chain.png',dpi=150);plt.close(fig)
