# -*- coding: utf-8 -*-
"""Phase-window analysis for TASK3 ±15 mm violations from a recording CSV."""
from __future__ import annotations
import json
import math
from pathlib import Path
import pandas as pd
import numpy as np

OUT = Path("qa_task3_15mm_plan")
OUT.mkdir(exist_ok=True)

CSV = Path("serial_monitor/recordings/20260919_172417_9c43b6.csv")
# Also compare the known-good diagnostic era baseline
BASE = Path("serial_monitor/recordings/20260919_135817_b213d5.csv")


def load_task3(path: Path) -> pd.DataFrame:
    df = pd.read_csv(path, low_memory=False)
    # field names from serial_monitor
    need = ["mode", "phase", "task_elapsed_ms", "tracking_error", "tracking_samples",
            "tracking_violations", "ball_pos", "kp_used", "kd_used", "kff_used",
            "angle_err", "bias_deg", "sample_index"]
    for c in need:
        if c not in df.columns:
            raise SystemExit(f"missing {c} in {path}")
    t3 = df[(df["mode"] == 5) & (df["phase"] == 1)].copy()
    t3 = t3.sort_values("sample_index").reset_index(drop=True)
    return t3


def split_runs(t3: pd.DataFrame):
    runs = []
    cur = []
    prev = None
    for _, row in t3.iterrows():
        el = float(row["task_elapsed_ms"])
        if prev is not None and el + 2000 < prev:
            if cur:
                runs.append(pd.DataFrame(cur))
            cur = []
        cur.append(row)
        prev = el
    if cur:
        runs.append(pd.DataFrame(cur))
    return runs


def sine_fit(t, y, period=4.0):
    w = 2 * math.pi / period
    A = np.c_[np.sin(w * t), np.cos(w * t), np.ones_like(t)]
    c, *_ = np.linalg.lstsq(A, y, rcond=None)
    return float(np.hypot(c[0], c[1])), float(np.degrees(np.atan2(c[1], c[0]))), float(c[2])


def analyze_run(run: pd.DataFrame, label: str, steady_lo=40.0, steady_hi=None):
    el = run["task_elapsed_ms"].astype(float) / 1000.0
    t0, t1 = el.iloc[0], el.iloc[-1]
    if steady_hi is None:
        steady_hi = t1
    mask = (el >= steady_lo) & (el < steady_hi)
    # Prefer post-warmup if long enough
    if mask.sum() < 80:
        mask = el >= min(8.0, t1 * 0.2)
    seg = run.loc[mask].copy()
    if len(seg) < 30:
        return {"label": label, "ok": False, "n": len(seg), "span": [t0, t1]}

    err = seg["tracking_error"].astype(float)
    aerr = seg["angle_err"].astype(float)
    el_s = seg["task_elapsed_ms"].astype(float) / 1000.0
    pos = seg["ball_pos"].astype(float)
    phase = el_s % 4.0

    samp0, viol0 = float(seg["tracking_samples"].iloc[0]), float(seg["tracking_violations"].iloc[0])
    samp1, viol1 = float(seg["tracking_samples"].iloc[-1]), float(seg["tracking_violations"].iloc[-1])
    dn, dv = samp1 - samp0, viol1 - viol0

    bins = np.linspace(0, 4, 21)
    idx = np.digitize(phase.values, bins) - 1
    windows = []
    for b in range(20):
        m = idx == b
        if m.sum() < 10:
            continue
        e = err.values[m]
        windows.append({
            "phase_s": f"{bins[b]:.1f}-{bins[b+1]:.1f}",
            "n": int(m.sum()),
            "rms": float(np.sqrt(np.mean(e * e))),
            "p95": float(np.percentile(np.abs(e), 95)),
            "over15_pct": float(100 * np.mean(np.abs(e) > 15)),
            "max_abs": float(np.max(np.abs(e))),
        })
    windows.sort(key=lambda w: -w["over15_pct"])

    # Startup vs steady controller rates
    full_dn = float(run["tracking_samples"].iloc[-1] - run["tracking_samples"].iloc[0])
    full_dv = float(run["tracking_violations"].iloc[-1] - run["tracking_violations"].iloc[0])
    start = run[el < 8.0]
    if len(start) >= 5:
        s_dn = float(start["tracking_samples"].iloc[-1] - start["tracking_samples"].iloc[0])
        s_dv = float(start["tracking_violations"].iloc[-1] - start["tracking_violations"].iloc[0])
        start_over = (s_dv / s_dn) if s_dn > 5 else None
    else:
        start_over = None

    fit = sine_fit(el_s.values, pos.values)
    return {
        "label": label,
        "ok": True,
        "span_s": [float(t0), float(t1)],
        "steady_window_s": [float(el_s.iloc[0]), float(el_s.iloc[-1])],
        "n": int(len(seg)),
        "kp_kv_ka": [float(seg["kp_used"].iloc[-1]), float(seg["kd_used"].iloc[-1]), float(seg["kff_used"].iloc[-1])],
        "bias_deg_end": float(seg["bias_deg"].iloc[-1]) if "bias_deg" in seg and pd.notna(seg["bias_deg"].iloc[-1]) else None,
        "err_rms": float(np.sqrt(np.mean(err * err))),
        "err_p95": float(np.percentile(np.abs(err), 95)),
        "err_max": float(np.max(np.abs(err))),
        "telemetry_over15": float(np.mean(np.abs(err) > 15)),
        "controller_over15": (dv / dn) if dn > 10 else None,
        "controller_dn_dv": [dn, dv],
        "full_run_controller_over15": (full_dv / full_dn) if full_dn > 10 else None,
        "startup_0_8s_controller_over15": start_over,
        "angle_rms": float(np.sqrt(np.mean(aerr * aerr))),
        "angle_p95": float(np.percentile(np.abs(aerr), 95)),
        "pos_fit_amp_phase_off": list(fit),
        "worst_phase_windows": windows[:6],
        "all_phase_windows": windows,
    }


def main():
    results = {"sources": {}, "conclusion_hints": []}
    for path, tag in [(CSV, "session_172417"), (BASE, "session_135817_diag_era")]:
        if not path.exists():
            continue
        t3 = load_task3(path)
        runs = split_runs(t3)
        results["sources"][tag] = {
            "path": str(path),
            "n_task3_rows": len(t3),
            "n_runs": len(runs),
            "run_lengths": [len(r) for r in runs],
            "runs": [],
        }
        # Analyze longest runs (most informative)
        ranked = sorted(runs, key=len, reverse=True)
        for i, run in enumerate(ranked[:4]):
            label = f"{tag}_run{i}_n{len(run)}"
            # For long runs use [40, end) ; for short use [8, end)
            el = run["task_elapsed_ms"].astype(float) / 1000.0
            lo = 40.0 if el.iloc[-1] >= 80 else 8.0
            info = analyze_run(run, label, steady_lo=lo)
            results["sources"][tag]["runs"].append(info)

    # Write phase CSV for the primary long run of newest session
    primary = None
    for run_info in results["sources"].get("session_172417", {}).get("runs", []):
        if run_info.get("ok") and (primary is None or run_info["n"] > primary["n"]):
            primary = run_info
    if primary and primary.get("all_phase_windows"):
        pd.DataFrame(primary["all_phase_windows"]).to_csv(OUT / "phase_windows_primary.csv", index=False)

    (OUT / "analysis.json").write_text(json.dumps(results, indent=2, ensure_ascii=False), encoding="utf-8")
    print(json.dumps({
        "out": str(OUT),
        "summary": {
            tag: {
                "n_runs": src["n_runs"],
                "best": [{k: r.get(k) for k in (
                    "label", "ok", "span_s", "steady_window_s", "n", "telemetry_over15",
                    "controller_over15", "startup_0_8s_controller_over15", "err_rms", "err_max",
                    "pos_fit_amp_phase_off", "worst_phase_windows", "kp_kv_ka", "bias_deg_end",
                    "angle_rms")} for r in src["runs"] if r.get("ok")][:2]
            } for tag, src in results["sources"].items()
        }
    }, indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()
