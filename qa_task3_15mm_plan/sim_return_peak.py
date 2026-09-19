# -*- coding: utf-8 -*-
"""Log-constrained TASK3 closed-loop sim. Does not flash or edit firmware.

Plant: a = B*(encoder_angle - theta0) + D*v, fitted from rollback run 8
(qa_task3_172417/rollback_audit/dynamics.json). Inner loop copies
Profile_AngleFrequency + 1.0/0.3 hysteresis. Outer loop copies Task3_Update.
Not a calibrated mechanical model; only for ranking candidate patches.
"""
from __future__ import annotations

import json
import math
from pathlib import Path

import numpy as np
import pandas as pd

ROOT = Path(__file__).resolve().parents[1]
OUT = Path(__file__).resolve().parent
LOG = ROOT / "qa_task3_172417" / "rollback_followup" / "new_run.csv"

AMP = 80.0
OMEGA = math.pi / 2.0
LEAD_S = 0.110
OFFSET = 8.2
KP, KV, KA = 0.10, 0.10, 0.012
GAIN = 1.5
NEUTRAL = 39.2
U_MIN, U_MAX = -30.0, 30.0
DEG_PER_STEP = 0.1125
CTRL_MS = 20
VISION_MS = 20
POS_TAU = 0.015
BIAS_GAIN = 0.03
BIAS_STEP = 0.3
BIAS_LIMIT = 2.0
WARMUP_S = 8.0

# Rollback run 8, 9-point fit excluding |x|>85 mm
B_ACCEL = -21.76
THETA0 = 36.41
D_VEL = -0.276


def clamp(x, lo, hi):
    return lo if x < lo else hi if x > hi else x


def reference(t):
    x = AMP * math.sin(OMEGA * t)
    v = AMP * OMEGA * math.cos(OMEGA * t)
    a = -OMEGA * OMEGA * x
    return x, v, a


def angle_freq(error_deg):
    e = abs(error_deg)
    if e > 30.0:
        return 2200
    hz = e * 160.0
    hz = clamp(hz, 200.0, 800.0)
    return int(hz / 50.0 + 0.5) * 50


class Task3Sim:
    def __init__(self, slew=70.0, vel_tau=0.025, brake_limit=None):
        self.slew = slew
        self.vel_tau = vel_tau
        self.brake_limit = brake_limit
        self.command = 0.0
        self.filt_x = 0.0
        self.filt_v = 0.0
        self.tick_ms = None
        self.start_ms = 0
        self.init = False
        self.error = 0.0
        self.samples = 0
        self.violations = 0
        self.max_error = 0.0
        self.bias = 0.0
        self.cycle_area = 0.0
        self.cycle_cov = 0
        self.cycle_lim = 0
        self.bias_cycles = 0
        self.p_out = self.d_out = self.ff = self.raw = 0.0
        self.d_raw = 0.0
        self.limit_flags = 0

    def accumulate_bias(self, prev_ms, prev_err, elapsed_ms):
        cursor = prev_ms
        interval = elapsed_ms - prev_ms
        if interval <= 0:
            return
        begin = prev_err
        while cursor < elapsed_ms:
            remaining = 4000 - (cursor % 4000)
            duration = elapsed_ms - cursor
            if duration > remaining:
                duration = remaining
            end = cursor + duration
            end_err = prev_err + (self.error - prev_err) * ((end - prev_ms) / interval)
            self.cycle_area += 0.5 * (begin + end_err) * duration
            self.cycle_cov += duration
            self.cycle_lim |= self.limit_flags
            if duration == remaining:
                if self.cycle_cov == 4000:
                    mean = self.cycle_area / 4000.0
                    self.bias_cycles += 1
                    step = clamp(BIAS_GAIN * mean, -BIAS_STEP, BIAS_STEP)
                    blocked = end <= int(WARMUP_S * 1000) or (
                        (step > 0 and (self.cycle_lim & 1)) or
                        (step < 0 and (self.cycle_lim & 2)))
                    if not blocked:
                        wanted = self.bias + step
                        self.bias = clamp(wanted, -BIAS_LIMIT, BIAS_LIMIT)
                self.cycle_area = 0.0
                self.cycle_cov = 0
                self.cycle_lim = 0
            cursor = end
            begin = end_err

    def update(self, measured, tick_ms, seed):
        if self.tick_ms is not None and tick_ms <= self.tick_ms:
            return self.command
        elapsed = tick_ms - self.start_ms
        x_ref, v_ref, a_ref = reference(elapsed * 0.001)
        xc, vc, ac = reference(elapsed * 0.001 + LEAD_S)
        xc += OFFSET
        prev_ms = elapsed if self.tick_ms is None else (self.tick_ms - self.start_ms)
        prev_err = self.error
        self.error = x_ref - measured
        self.max_error = max(self.max_error, abs(self.error))
        self.samples += 1
        if abs(self.error) > 15.0:
            self.violations += 1
        if not self.init:
            self.filt_x = measured
            self.tick_ms = tick_ms
            self.command = clamp(seed, U_MIN, U_MAX)
            self.init = True
            self.raw = self.command
            return self.command
        interval = tick_ms - self.tick_ms
        self.accumulate_bias(prev_ms, prev_err, elapsed)
        dt = interval * 0.001
        prev = self.filt_x
        self.filt_x += dt / (POS_TAU + dt) * (measured - self.filt_x)
        raw_v = clamp((self.filt_x - prev) / dt, -500.0, 500.0)
        self.filt_v += dt / (self.vel_tau + dt) * (raw_v - self.filt_v)
        self.tick_ms = tick_ms
        self.p_out = KP * (xc - self.filt_x)
        self.d_raw = KV * (vc - self.filt_v)
        self.d_out = self.d_raw
        if self.brake_limit is not None and self.d_out * vc < 0.0:
            self.d_out = clamp(self.d_out, -self.brake_limit, self.brake_limit)
        self.ff = KA * ac
        self.raw = GAIN * (self.p_out + self.d_out + self.ff) + self.bias
        self.limit_flags = (1 if self.raw >= U_MAX else 0) | (2 if self.raw <= U_MIN else 0)
        target = clamp(self.raw, U_MIN, U_MAX)
        self.command += clamp(target - self.command, -self.slew * dt, self.slew * dt)
        self.command = clamp(self.command, U_MIN, U_MAX)
        return self.command


class Motor:
    def __init__(self):
        self.angle = NEUTRAL
        self.dir = -1
        self.freq = 0

    def step(self, target, dt):
        err = target - self.angle
        while err > 180:
            err -= 360
        while err < -180:
            err += 360
        if self.dir == -1:
            if abs(err) <= 1.0:
                return
        else:
            if abs(err) <= 0.3:
                self.dir = -1
                self.freq = 0
                return
        new_dir = 1 if err > 0 else 0
        if new_dir != self.dir:
            self.dir = new_dir
        self.freq = angle_freq(err)
        self.angle += (1 if err > 0 else -1) * self.freq * DEG_PER_STEP * dt


def simulate(duration_s=56.0, slew=70.0, vel_tau=0.025, brake_limit=None,
             b=B_ACCEL, theta0=THETA0, d_vel=D_VEL, boundary=-102.0,
             vision_delay_s=0.020, coulomb=8.0):
    ctrl = Task3Sim(slew=slew, vel_tau=vel_tau, brake_limit=brake_limit)
    motor = Motor()
    x = 0.0
    v = 0.0
    t = 0.0
    dt = 0.001
    last_vision = -VISION_MS / 1000.0
    delay_n = max(1, int(round(vision_delay_s / dt)))
    hist = [0.0] * delay_n
    rows = []
    seed = NEUTRAL - motor.angle
    while t < duration_s - 1e-9:
        target_angle = clamp(NEUTRAL - ctrl.command, NEUTRAL + U_MIN, NEUTRAL + U_MAX)
        motor.step(target_angle, dt)
        a = b * (motor.angle - theta0) + d_vel * v - coulomb * math.tanh(v / 8.0)
        v += a * dt
        x += v * dt
        if x <= boundary:
            x = boundary
            v = abs(v) * 0.35
        if x >= 115.0:
            x = 115.0
            v = -abs(v) * 0.35
        hist.append(x)
        delayed = hist[-delay_n]
        if t - last_vision >= VISION_MS / 1000.0 - 1e-12:
            meas = float(round(delayed))
            tick = int(round(t * 1000.0))
            ctrl.update(meas, tick, seed)
            last_vision = t
        x_ref, _, _ = reference(t)
        if abs((t * 1000.0) % 100.0) < 0.6:
            rows.append((t, x, x_ref, x_ref - x, v, ctrl.filt_v, ctrl.command,
                         ctrl.raw, ctrl.d_raw, ctrl.d_out, motor.angle, target_angle,
                         ctrl.bias, ctrl.violations, ctrl.samples))
        t += dt
    rec = np.array(rows)
    return rec, ctrl


def plant_cost(m, target):
    return ((m["min_mm"] - target["min_mm"]) / 8.0) ** 2 + (
        (m["rms_mm"] - target["rms_mm"]) / 4.0) ** 2 + (
        (m["over15"] - target["over15"]) / 0.03) ** 2 + (
        ((m["return_1p6_2p2_over15"] or 0) - target["return_1p6_2p2_over15"]) / 0.08) ** 2


def calibrate(target):
    """Coarse grid so baseline can form a return dip; not a physical ID."""
    best = None
    for b in (-18.0, -24.0, -32.0, -40.0):
        for d_vel in (-0.05, -0.15, -0.28):
            for theta0 in (36.4, 38.0, 39.2):
                rec, _ = simulate(b=b, d_vel=d_vel, theta0=theta0, coulomb=12.0)
                m = metrics(rec)
                c = plant_cost(m, target)
                if best is None or c < best[0]:
                    best = (c, dict(b=b, d_vel=d_vel, theta0=theta0, coulomb=12.0), m)
    return best


def metrics(rec, lo=12.0, hi=56.0):
    t = rec[:, 0]
    err = rec[:, 3]
    m = (t >= lo) & (t < hi)
    e = err[m]
    ph = t[m] % 4.0
    win = (ph >= 1.6) & (ph < 2.2)
    return {
        "n": int(m.sum()),
        "mean_mm": float(e.mean()),
        "rms_mm": float(np.sqrt(np.mean(e * e))),
        "min_mm": float(e.min()),
        "max_mm": float(e.max()),
        "over15": float(np.mean(np.abs(e) > 15)),
        "return_1p6_2p2_over15": float(np.mean(np.abs(e[win]) > 15)) if win.any() else None,
        "return_1p6_2p2_min": float(e[win].min()) if win.any() else None,
        "pos_min": float(rec[m, 1].min()),
        "pos_max": float(rec[m, 1].max()),
    }


def log_metrics(path: Path):
    d = pd.read_csv(path)
    t = d.task_elapsed_ms / 1000.0
    q = d[(t >= 12) & (t < 56)]
    err = q.tracking_error.astype(float)
    ph = (q.task_elapsed_ms / 1000.0) % 4.0
    win = (ph >= 1.6) & (ph < 2.2)
    return {
        "source": str(path),
        "n": int(len(q)),
        "mean_mm": float(err.mean()),
        "rms_mm": float(np.sqrt(np.mean(err * err))),
        "min_mm": float(err.min()),
        "max_mm": float(err.max()),
        "over15": float(np.mean(np.abs(err) > 15)),
        "return_1p6_2p2_over15": float(np.mean(np.abs(err[win]) > 15)),
        "return_1p6_2p2_min": float(err[win].min()),
        "pos_min": float(q.ball_pos.min()),
        "pos_max": float(q.ball_pos.max()),
    }


def main():
    measured = log_metrics(LOG) if LOG.exists() else {
        "min_mm": -19.7, "rms_mm": 8.0, "over15": 0.052,
        "return_1p6_2p2_over15": 0.167, "return_1p6_2p2_min": -19.7,
    }
    print("calibrating plant to rollback 12-56 s metrics...", flush=True)
    cost, plant, cal_m = calibrate(measured)
    print("calibrated", plant, "cost", round(cost, 3), "metrics", cal_m, flush=True)
    sim_kw = dict(b=plant["b"], d_vel=plant["d_vel"], theta0=plant["theta0"],
                  coulomb=plant["coulomb"])
    cases = [
        ("baseline", dict()),
        ("brake_lim_2.0", dict(brake_limit=2.0)),
        ("brake_lim_1.5", dict(brake_limit=1.5)),
        ("brake_lim_1.0", dict(brake_limit=1.0)),
        ("vel_tau_015", dict(vel_tau=0.015)),
        ("vel_tau_040", dict(vel_tau=0.040)),
        ("vel_tau_060", dict(vel_tau=0.060)),
        ("slew_90", dict(slew=90.0)),
        ("slew_110", dict(slew=110.0)),
        ("brake_1.5_slew_90", dict(brake_limit=1.5, slew=90.0)),
    ]
    results = []
    for name, kw in cases:
        rec, ctrl = simulate(**sim_kw, **kw)
        m = metrics(rec)
        m["name"] = name
        m["params"] = {k: kw.get(k, default) for k, default in
                       (("slew", 70.0), ("vel_tau", 0.025), ("brake_limit", None))}
        m["controller_over15"] = (ctrl.violations / ctrl.samples) if ctrl.samples else None
        results.append(m)
        print(f"{name:20s} rms={m['rms_mm']:6.2f} min={m['min_mm']:7.2f} "
              f"over15={100*m['over15']:5.2f}%  ret_over={100*(m['return_1p6_2p2_over15'] or 0):5.2f}% "
              f"ret_min={m['return_1p6_2p2_min']}")

    ranked = sorted(results, key=lambda r: (
        r["return_1p6_2p2_over15"] if r["return_1p6_2p2_over15"] is not None else 9,
        r["over15"], r["rms_mm"]))
    baseline = next(r for r in results if r["name"] == "baseline")
    improved = [r for r in ranked if r["name"] != "baseline"
                and r["return_1p6_2p2_over15"] is not None
                and r["return_1p6_2p2_over15"] < baseline["return_1p6_2p2_over15"] - 1e-6
                and r["over15"] <= baseline["over15"] + 0.01
                and r["pos_min"] > -99]
    payload = {
        "disclaimer": "Plant is grid-fit to match rollback 12-56 s error stats, not a lab calibration. "
                      "Use to rank patches only; ±15 mm still needs a bench run.",
        "plant": {**plant, "inner": "160 Hz/deg, 200-800 Hz, hyst 1.0/0.3, 0.1125 deg/step",
                  "vision_delay_s": 0.020, "cal_cost": cost, "cal_metrics": cal_m},
        "measured_rollback_12_56s": measured,
        "cases": results,
        "ranked": [r["name"] for r in ranked],
        "recommended": improved[0]["name"] if improved else None,
        "recommend_reason": (
            "Lowest return-window over15 among cases that do not raise overall over15 "
            "and do not hit the -102 mm wall in sim." if improved else
            "No candidate beat baseline on the return window without other regressions."),
    }
    (OUT / "sim_results.json").write_text(
        json.dumps(payload, indent=2, ensure_ascii=False), encoding="utf-8")

    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        print("plot skipped")
        print("wrote", OUT / "sim_results.json")
        return payload

    fig, ax = plt.subplots(2, 1, figsize=(10, 7), sharex=True)
    for name, extra in [("baseline", {}), ("brake_lim_1.5", {"brake_limit": 1.5}),
                        ("slew_90", {"slew": 90.0}), ("vel_tau_040", {"vel_tau": 0.040})]:
        rec, _ = simulate(**sim_kw, **extra)
        t = rec[:, 0]
        msk = (t >= 48) & (t < 52)
        ax[0].plot(t[msk], rec[msk, 1], label=name)
        ax[1].plot(t[msk], rec[msk, 3], label=name)
    tref = np.linspace(48, 52, 400)
    ax[0].plot(tref, AMP * np.sin(OMEGA * tref), "k--", alpha=0.5, label="x_ref")
    ax[1].axhline(-15, color="r", ls=":", lw=1)
    ax[1].axhline(15, color="r", ls=":", lw=1)
    ax[0].set_ylabel("ball pos (mm)")
    ax[1].set_ylabel("error (mm)")
    ax[1].set_xlabel("t (s), one return cycle")
    ax[0].legend()
    ax[0].grid(alpha=0.25)
    ax[1].grid(alpha=0.25)
    fig.suptitle("Sim after plant match to rollback stats (not a hardware prediction)")
    fig.tight_layout()
    fig.savefig(OUT / "sim_return_cycle.png", dpi=140)
    print("wrote", OUT / "sim_results.json")
    return payload


if __name__ == "__main__":
    main()
