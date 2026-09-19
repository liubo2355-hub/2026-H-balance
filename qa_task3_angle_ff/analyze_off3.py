# -*- coding: utf-8 -*-
"""Analyze FF-off follow-up export (3) without editing the source CSVs."""
from pathlib import Path
import json
import hashlib
import sys
import numpy as np
import pandas as pd
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

ROOT = Path(__file__).resolve().parents[1]
OUT = Path(__file__).resolve().parent / "off_followup3"
OUT.mkdir(exist_ok=True)
sys.path.insert(0, str(ROOT / "serial_monitor"))
from diagnostic import decode_diagnostic, DIAG_FIELDS

BASE = Path(r"D:\09_BrowserDownload\ChromeDownload")
PATHS = [
    BASE / "20260919_135817_b213d5 (3).csv",
    BASE / "20260919_135817_b213d5_diagnostic (3).csv",
]
n = pd.read_csv(PATHS[0])
d = pd.read_csv(PATHS[1])
print("normal", len(n), "diag", len(d), flush=True)

# verify a sample of diagnostic CRC rather than all 230k (slow)
rng = np.random.default_rng(0)
idx = rng.choice(len(d), size=min(400, len(d)), replace=False)
for i in idx:
    decoded = decode_diagnostic(d.iloc[i]["wire_frame"])
    assert decoded is not None
    for key in DIAG_FIELDS:
        assert abs(decoded[key] - d.iloc[i][key]) < 1e-6, (i, key)

d["start"] = (d.receive_ms - d.task_elapsed_ms) % 2**32
d["t"] = d.task_elapsed_ms / 1000.0
n["boot"] = (n.t_ms.diff() < 0).cumsum()
n5 = n[n["mode"] == 5].copy()


def stats(q):
    e = q.tracking_error.astype(float)
    num = int(q.tracking_violations.iloc[-1] - q.tracking_violations.iloc[0])
    den = int(q.tracking_samples.iloc[-1] - q.tracking_samples.iloc[0])
    return dict(
        n=len(q),
        range_s=[float(q.t.iloc[0]), float(q.t.iloc[-1])],
        mean_mm=float(e.mean()),
        rms_mm=float(np.sqrt(np.mean(e**2))),
        min_mm=float(e.min()),
        max_mm=float(e.max()),
        max_abs_mm=float(e.abs().max()),
        over15_count=num,
        sample_count_increment=den,
        over15_fraction=(num / den) if den else None,
        csv_over15=float((e.abs() > 15).mean()),
        p95=float(np.percentile(e.abs(), 95)),
        p99=float(np.percentile(e.abs(), 99)),
        angle_rms_deg=float(np.sqrt(np.mean(q.angle_err.astype(float) ** 2))),
        bias_range_deg=[float(q.bias_deg.min()), float(q.bias_deg.max())],
        amp_pos=float((q.ball_pos.max() - q.ball_pos.min()) / 2),
    )


print("\n=== diagnostic runs (by reconstructed start) ===")
run_info = []
for start, g in d.groupby("start"):
    g = g.sort_values("task_elapsed_ms")
    te = g.task_elapsed_ms.astype(float)
    if te.max() - te.min() < 2000:
        continue
    info = dict(
        start=int(start),
        n=len(g),
        t0=float(te.min() / 1000),
        t1=float(te.max() / 1000),
        samples0=int(g.tracking_samples.iloc[0]),
        samples1=int(g.tracking_samples.iloc[-1]),
        viol0=int(g.tracking_violations.iloc[0]),
        viol1=int(g.tracking_violations.iloc[-1]),
        max_abs=float(g.tracking_error.abs().max()),
        mean=float(g.tracking_error.mean()),
        bias0=float(g.bias_deg.iloc[0]),
        bias1=float(g.bias_deg.iloc[-1]),
    )
    run_info.append(info)
    print(
        f"start={start} n={len(g)} t={info['t0']:.1f}-{info['t1']:.1f}s "
        f"mean={info['mean']:+.2f} maxabs={info['max_abs']:.2f} "
        f"bias {info['bias0']:+.2f}->{info['bias1']:+.2f} "
        f"samp {info['samples0']}-{info['samples1']} viol {info['viol0']}-{info['viol1']}",
        flush=True,
    )

print("\n=== normal CSV boots (mode5) ===")
for boot, g in n5.groupby("boot"):
    g = g.sort_values("t_ms")
    print(
        f"boot={boot} n={len(g)} t_ms {g.t_ms.min():.0f}-{g.t_ms.max():.0f} "
        f"task {g.task_elapsed_ms.min()/1000:.1f}-{g.task_elapsed_ms.max()/1000:.1f}s "
        f"kv={g.kd_used.iloc[-1]:.3f} ka={g.kff_used.iloc[-1]:.3f} "
        f"pre_out {g.pre_out.min():.3f}..{g.pre_out.max():.3f} "
        f"err_mean={g.tracking_error.mean():+.2f} maxabs={g.tracking_error.abs().max():.2f} "
        f"bias {g.bias_deg.iloc[0]:+.2f}->{g.bias_deg.iloc[-1]:+.2f}",
        flush=True,
    )

# pick longest recent diagnostic run as the one to score
run_info.sort(key=lambda x: x["t1"] - x["t0"], reverse=True)
primary = run_info[0]
q = d[d.start == primary["start"]].copy().sort_values("t").reset_index(drop=True)
print("\nPRIMARY start", primary["start"], "duration", primary["t1"] - primary["t0"], flush=True)

# match ordinary rows
n["start_est"] = (n.t_ms - n.task_elapsed_ms) % 2**32
# t_ms wrap-ish; also try merge on tracking_samples
j = n.merge(q, on=["task_elapsed_ms", "tracking_samples"], suffixes=("_n", "_d"), how="inner")
print("inner merge on te+samples", len(j), flush=True)
if len(j) > 10:
    print(
        "matched pre_out", float(j.pre_out.min()), float(j.pre_out.max()),
        "kv", j.kd_used.drop_duplicates().tolist(),
        "ka", j.kff_used.drop_duplicates().tolist(),
        flush=True,
    )

windows = {}
for lo, hi in [(0, None), (8, None), (12, 52), (40, 52), (100, 220), (40, None), (100, None)]:
    hi2 = q.t.max() if hi is None else hi
    w = q[(q.t >= lo) & (q.t < hi2)]
    if len(w) < 20:
        windows[f"{lo}_{hi}"] = {"n": 0}
        continue
    s = stats(w)
    windows[f"{lo}_{hi}"] = s
    print(
        f"win {lo}-{hi2:.1f}s n={s['n']} mean={s['mean_mm']:+.2f} rms={s['rms_mm']:.2f} "
        f"max={s['max_abs_mm']:.2f} ctrl_over15={100*(s['over15_fraction'] or 0):.2f}% "
        f"csv_over15={100*s['csv_over15']:.2f}% p95={s['p95']:.2f} p99={s['p99']:.2f} "
        f"bias={s['bias_range_deg']}",
        flush=True,
    )

# last 20s of primary
tmax = q.t.max()
w20 = q[q.t >= max(8.0, tmax - 20)]
s20 = stats(w20)
print("last20", json.dumps(s20), flush=True)

# cycle stats after warmup
cyc = []
for cycle, g in q.groupby((q.t // 4).astype(int)):
    if g.t.min() < 8:
        continue
    cyc.append(dict(cycle=int(cycle), start_s=int(cycle * 4), **stats(g)))
pd.DataFrame(cyc).to_csv(OUT / "primary_cycles.csv", index=False)
over_cycles = [c for c in cyc if c["max_abs_mm"] > 15]
print(f"cycles after 8s: {len(cyc)}, cycles with |e|max>15: {len(over_cycles)}", flush=True)
if over_cycles:
    print("first 8 over cycles", [(c["start_s"], round(c["max_abs_mm"], 2)) for c in over_cycles[:8]], flush=True)

worst = q.loc[q.tracking_error.abs().idxmax()]
print("worst t", float(worst.t), "err", float(worst.tracking_error), "pos", float(worst.ball_pos), flush=True)

result = dict(
    sources=[dict(path=str(p), sha256=hashlib.sha256(p.read_bytes()).hexdigest(), n=int(len(pd.read_csv(p) if False else [])) ) for p in PATHS],
    normal_rows=int(len(n)),
    diag_rows=int(len(d)),
    diagnostic_runs=run_info,
    primary=primary,
    windows=windows,
    last20=s20,
    matched_normal=int(len(j)),
    matched_pre_out=[float(j.pre_out.min()), float(j.pre_out.max())] if len(j) else None,
    matched_gains=j[["kp_used", "kd_used", "kff_used"]].drop_duplicates().to_dict("records") if len(j) else None,
    cycles_after8=len(cyc),
    cycles_over15=len(over_cycles),
    worst=dict(t=float(worst.t), err=float(worst.tracking_error), pos=float(worst.ball_pos)),
)
# fix dummy n in sources
result["sources"] = [
    dict(path=str(p), sha256=hashlib.sha256(p.read_bytes()).hexdigest()) for p in PATHS
]
(OUT / "statistics.json").write_text(json.dumps(result, indent=2), encoding="utf-8")

plt.rcParams.update({"font.family": "Microsoft YaHei", "axes.unicode_minus": False, "font.size": 10})
fig, axs = plt.subplots(3, 1, figsize=(12, 9), sharex=False, layout="constrained")
axs[0].axhspan(-15, 15, color="#eaf4e9")
axs[0].plot(q.t, q.tracking_error, lw=0.6, color="#2874b3")
for v in (-15, 15):
    axs[0].axhline(v, ls="--", color="#ba5454", lw=0.8)
axs[0].set_ylabel("tracking_error mm")
axs[0].set_title(f"diag start={primary['start']}  {primary['t0']:.1f}-{primary['t1']:.1f}s")
axs[1].plot(q.t, q.ball_pos, lw=0.6, label="pos")
axs[1].plot(q.t, q.reference_position, lw=0.6, alpha=0.7, label="ref")
axs[1].legend()
axs[1].set_ylabel("mm")
axs[2].plot(q.t, q.bias_deg, lw=0.8, color="#6a4c93")
axs[2].set_ylabel("bias_deg")
axs[2].set_xlabel("task s")
fig.savefig(OUT / "primary.png", dpi=120)
print("wrote", OUT, flush=True)
