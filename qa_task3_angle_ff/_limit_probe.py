# -*- coding: utf-8 -*-
from pathlib import Path
import numpy as np
import pandas as pd

d = pd.read_csv(Path(r"D:\09_BrowserDownload\ChromeDownload\20260919_135817_b213d5_diagnostic (3).csv"))
d["start"] = (d.receive_ms - d.task_elapsed_ms) % 2**32
d["t"] = d.task_elapsed_ms / 1000.0
q = d[(d.start == 786271)].sort_values("t").reset_index(drop=True)
q = q[(q.t >= 200) & (q.t < 1400)]
print("n", len(q))

raw, out = q.pid_raw.astype(float), q.pid_out.astype(float)
print(f"|raw| max {raw.abs().max():.2f} p99 {np.percentile(raw.abs(),99):.2f} (clamp at 30)")
print(f"saturated(clamp30) frac {q.saturated.mean():.4f}")
print(f"command_limited frac {q.command_limited.mean():.4f}")
slew = (raw - out).abs()
print(f"|raw-out| mean {slew.mean():.3f} p95 {np.percentile(slew,95):.3f} max {slew.max():.3f}")
# implied slew usage: change of pid_out per 20 ms vs 70 deg/s -> 1.4 deg per tick
d_out = out.diff().abs().dropna()
print(f"|d(pid_out)| per tick p95 {np.percentile(d_out,95):.3f} max {d_out.max():.3f} (slew cap 1.4 deg/tick)")
print(f"ticks at slew cap (>1.39) frac {float((d_out>1.39).mean()):.4f}")

ang = q.angle_err.astype(float)
print(f"\nangle_err rms {np.sqrt((ang**2).mean()):.3f} p95 {np.percentile(ang.abs(),95):.3f} max {ang.abs().max():.3f}")
cmd = q.target_angle.astype(float)
print(f"target_angle swing {cmd.max()-cmd.min():.2f} deg, std {cmd.std():.2f}")
print(f"actual angle swing {q.angle.max()-q.angle.min():.2f} deg")

# ball amplitude by sine fit on reference_position vs ball_pos
t = q.t.values
w = 2 * np.pi / 4.0
A = np.c_[np.sin(w * t), np.cos(w * t), np.ones_like(t)]
for name, y in [("ref", q.reference_position.values), ("pos", q.ball_pos.values)]:
    c, *_ = np.linalg.lstsq(A, y, rcond=None)
    amp = np.hypot(c[0], c[1])
    ph = np.arctan2(c[1], c[0])
    print(f"{name}: amp={amp:.2f} mm phase={np.degrees(ph):+.2f} deg offset={c[2]:+.2f} mm")

# error vs phase
ph = (q.t % 4.0).values
err = q.tracking_error.astype(float).values
bins = np.linspace(0, 4, 21)
idx = np.digitize(ph, bins) - 1
print("\nphase(s) -> rms / p95 / frac>15")
for b in range(20):
    m = idx == b
    if m.sum() < 30:
        continue
    e = err[m]
    print(f"  {bins[b]:.1f}-{bins[b+1]:.1f}: rms={np.sqrt((e**2).mean()):5.2f} p95={np.percentile(np.abs(e),95):5.2f} over15={100*(np.abs(e)>15).mean():5.2f}%")
