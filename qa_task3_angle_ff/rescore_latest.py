# -*- coding: utf-8 -*-
"""Re-score only the latest TASK3 run from the serial_monitor buffer."""
from __future__ import annotations
import json, math, urllib.request

API = "http://127.0.0.1:8765/api/frames?since=0"
I = dict(angle=0, target=1, ball=2, angle_err=18, kp=19, kv=21, ka=22,
         freq=25, mode=26, phase=27, t_ms=41, elapsed=46, err=47,
         samp=50, viol=51, raw=13, out=14)

def fetch():
    with urllib.request.urlopen(API, timeout=5) as r:
        return json.load(r)

def rms(xs):
    return math.sqrt(sum(x*x for x in xs)/len(xs)) if xs else float("nan")

def pct(xs, p):
    ys = sorted(xs)
    return ys[min(len(ys)-1, max(0, int(round(p/100*(len(ys)-1)))))]

def sine_fit(t, y, period=4.0):
    w = 2*math.pi/period
    ss=sc=cc=s=c=o=sy=cy=oy=0.0
    for ti,yi in zip(t,y):
        si,ci=math.sin(w*ti),math.cos(w*ti)
        s+=si; c+=ci; o+=1; ss+=si*si; sc+=si*ci; cc+=ci*ci
        sy+=si*yi; cy+=ci*yi; oy+=yi
    M=[[ss,sc,s,sy],[sc,cc,c,cy],[s,c,o,oy]]
    for i in range(3):
        piv=max(range(i,3), key=lambda r: abs(M[r][i]))
        M[i],M[piv]=M[piv],M[i]
        if abs(M[i][i])<1e-12: return None
        f=M[i][i]
        for j in range(i,4): M[i][j]/=f
        for r in range(3):
            if r==i: continue
            f=M[r][i]
            for j in range(i,4): M[r][j]-=f*M[i][j]
    a,b,off=M[0][3],M[1][3],M[2][3]
    return math.hypot(a,b), math.degrees(math.atan2(b,a)), off

d = fetch()
rows = d.get("rows") or []
# Find latest contiguous TASK3 run: mode=5 phase=1, and t_ms near the end of buffer.
# Prefer frames whose MCU t_ms is within last 120s of max t_ms among TASK3 rows with Ka=0.012.
t3 = [r for r in rows if r["v"][I["mode"]]==5 and r["v"][I["phase"]]==1]
print("buffer task3 frames", len(t3), "total", len(rows))
if not t3:
    raise SystemExit("no task3")

# Split by resets of task_elapsed (elapsed drops)
runs = []
cur = []
prev_el = None
for r in t3:
    el = r["v"][I["elapsed"]]
    if prev_el is not None and el + 2000 < prev_el:
        if cur: runs.append(cur)
        cur = []
    cur.append(r)
    prev_el = el
if cur: runs.append(cur)

print("runs", len(runs), "lengths", [len(x) for x in runs[-5:]])
run = runs[-1]
# Drop first 8s startup
v0 = run[0]["v"]
start_el = v0[I["elapsed"]]
stable = [r for r in run if r["v"][I["elapsed"]] >= start_el + 8000]
use = stable if len(stable) >= 50 else run
print("using", len(use), "of", len(run), "after 8s trim; elapsed", use[0]["v"][I["elapsed"]], "->", use[-1]["v"][I["elapsed"]])

err=[r["v"][I["err"]] for r in use]
aerr=[r["v"][I["angle_err"]] for r in use]
freq=[r["v"][I["freq"]] for r in use]
raw=[r["v"][I["raw"]] for r in use]
out=[r["v"][I["out"]] for r in use]
t=[r["v"][I["elapsed"]]/1000 for r in use]
pos=[r["v"][I["ball"]] for r in use]
samp0,viol0=use[0]["v"][I["samp"]],use[0]["v"][I["viol"]]
samp1,viol1=use[-1]["v"][I["samp"]],use[-1]["v"][I["viol"]]
dn,dv=samp1-samp0,viol1-viol0
fit=sine_fit(t,pos)
print(json.dumps({
  "n": len(use),
  "span_s": t[-1]-t[0],
  "kp_kv_ka": [use[-1]["v"][I["kp"]], use[-1]["v"][I["kv"]], use[-1]["v"][I["ka"]]],
  "err_rms": rms(err),
  "err_p95": pct([abs(x) for x in err],95),
  "err_max": max(abs(x) for x in err),
  "telemetry_over15": sum(1 for x in err if abs(x)>15)/len(err),
  "controller_over15": (dv/dn) if dn>10 else None,
  "controller_dn_dv": [dn,dv],
  "angle_rms": rms(aerr),
  "angle_p95": pct([abs(x) for x in aerr],95),
  "angle_max": max(abs(x) for x in aerr),
  "freq_p95": pct(freq,95),
  "freq_max": max(freq),
  "freq_gt_800": sum(1 for f in freq if f>800)/len(freq),
  "limited": sum(1 for r,o in zip(raw,out) if abs(r-o)>0.05)/len(use),
  "pos_fit_amp_phase_off": fit,
}, indent=2))
