# -*- coding: utf-8 -*-
"""Pull serial_monitor frames and score TASK3 tracking / inner-loop lag."""
from __future__ import annotations

import json
import math
import sys
import time
import urllib.request
from collections import deque

API = "http://127.0.0.1:8765/api/frames?since=0"
I = {
    "angle": 0, "target_angle": 1, "ball_pos": 2, "kp": 19, "kv": 21, "ka": 22,
    "motor_freq": 25, "mode": 26, "phase": 27, "saturated": 31,
    "t_ms": 41, "task_elapsed_ms": 46, "tracking_error": 47,
    "tracking_samples": 50, "tracking_violations": 51, "angle_err": 18,
    "pid_raw": 13, "pid_out": 14,
}


def fetch():
    with urllib.request.urlopen(API, timeout=5) as r:
        return json.load(r)


def status_line(d):
    latest = d.get("latest") or {}
    v = latest.get("v") or []
    diag = d.get("diagnostic") or {}
    mode = v[I["mode"]] if len(v) > 26 else None
    return {
        "state": d.get("state"),
        "age": d.get("age"),
        "resets": d.get("resets"),
        "count": d.get("count"),
        "diag_hz": (diag or {}).get("rate_hz"),
        "diag_count": (diag or {}).get("count"),
        "mode": mode,
        "phase": v[I["phase"]] if len(v) > 27 else None,
        "kp": v[I["kp"]] if len(v) > 19 else None,
        "kv": v[I["kv"]] if len(v) > 21 else None,
        "ka": v[I["ka"]] if len(v) > 22 else None,
        "freq": v[I["motor_freq"]] if len(v) > 25 else None,
        "elapsed": v[I["task_elapsed_ms"]] if len(v) > 46 else None,
        "viol": v[I["tracking_violations"]] if len(v) > 51 else None,
        "samp": v[I["tracking_samples"]] if len(v) > 50 else None,
        "angle_err": v[I["angle_err"]] if len(v) > 18 else None,
        "t_ms": v[I["t_ms"]] if len(v) > 41 else None,
    }


def sine_fit(t, y, period=4.0):
    w = 2 * math.pi / period
    n = len(t)
    s = c = o = ss = sc = cc = sy = cy = oy = 0.0
    for ti, yi in zip(t, y):
        si, ci = math.sin(w * ti), math.cos(w * ti)
        s += si
        c += ci
        o += 1.0
        ss += si * si
        sc += si * ci
        cc += ci * ci
        sy += si * yi
        cy += ci * yi
        oy += yi
    A = [[ss, sc, s], [sc, cc, c], [s, c, o]]
    b = [sy, cy, oy]
    # 3x3 solve
    M = [A[i][:] + [b[i]] for i in range(3)]
    for i in range(3):
        piv = max(range(i, 3), key=lambda r: abs(M[r][i]))
        M[i], M[piv] = M[piv], M[i]
        if abs(M[i][i]) < 1e-12:
            return None
        fac = M[i][i]
        for j in range(i, 4):
            M[i][j] /= fac
        for r in range(3):
            if r == i:
                continue
            f = M[r][i]
            for j in range(i, 4):
                M[r][j] -= f * M[i][j]
    a, b1, off = M[0][3], M[1][3], M[2][3]
    amp = math.hypot(a, b1)
    phase = math.degrees(math.atan2(b1, a))
    return amp, phase, off


def summarize(rows):
    t3 = []
    for row in rows:
        v = row["v"]
        if v[I["mode"]] != 5 or v[I["phase"]] != 1:
            continue
        t3.append(v)
    if len(t3) < 20:
        return {"n": len(t3), "ok": False}
    err = [v[I["tracking_error"]] for v in t3]
    aerr = [v[I["angle_err"]] for v in t3]
    raw = [v[I["pid_raw"]] for v in t3]
    out = [v[I["pid_out"]] for v in t3]
    freq = [v[I["motor_freq"]] for v in t3]
    t = [v[I["task_elapsed_ms"]] / 1000.0 for v in t3]
    pos = [v[I["ball_pos"]] for v in t3]

    def rms(xs):
        return math.sqrt(sum(x * x for x in xs) / len(xs))

    def pct(xs, p):
        ys = sorted(xs)
        k = min(len(ys) - 1, max(0, int(round((p / 100.0) * (len(ys) - 1)))))
        return ys[k]

    limited = sum(1 for r, o in zip(raw, out) if abs(r - o) > 0.05) / len(t3)
    over15 = sum(1 for e in err if abs(e) > 15) / len(t3)
    fit = sine_fit(t, pos)
    span = t[-1] - t[0]
    samp0, viol0 = t3[0][I["tracking_samples"]], t3[0][I["tracking_violations"]]
    samp1, viol1 = t3[-1][I["tracking_samples"]], t3[-1][I["tracking_violations"]]
    dn = samp1 - samp0
    dv = viol1 - viol0
    ctrl_over = (dv / dn) if dn > 10 else None
    return {
        "ok": True,
        "n": len(t3),
        "span_s": span,
        "err_rms": rms(err),
        "err_p95": pct([abs(e) for e in err], 95),
        "err_max": max(abs(e) for e in err),
        "over15": over15,
        "controller_over15": ctrl_over,
        "controller_dn": dn,
        "angle_rms": rms(aerr),
        "angle_p95": pct([abs(e) for e in aerr], 95),
        "angle_max": max(abs(e) for e in aerr),
        "freq_p95": pct(freq, 95),
        "freq_max": max(freq),
        "limited": limited,
        "pos_fit": fit,
        "kv": t3[-1][I["kv"]],
        "ka": t3[-1][I["ka"]],
        "kp": t3[-1][I["kp"]],
    }


def wait_task3(timeout_s, want_no_diag=None):
    t0 = time.time()
    frozen_diag = None
    frozen_since = None
    while time.time() - t0 < timeout_s:
        d = fetch()
        s = status_line(d)
        print("WAIT", json.dumps(s, ensure_ascii=False), flush=True)
        diag = (d.get("diagnostic") or {}).get("latest") or {}
        cap = diag.get("capture_ms")
        if want_no_diag is True:
            if cap == frozen_diag:
                if frozen_since is None:
                    frozen_since = time.time()
            else:
                frozen_diag = cap
                frozen_since = time.time()
            diag_dead = frozen_since is not None and (time.time() - frozen_since) >= 4.0
        else:
            diag_dead = True
        if (
            s["state"] == "connected"
            and s["mode"] == 5
            and s["phase"] == 1
            and (s["age"] is None or s["age"] < 2)
            and diag_dead
        ):
            return d, s
        time.sleep(1.0)
    raise SystemExit("timeout waiting for TASK3")


def collect(seconds, min_seq=0):
    t0 = time.time()
    seen = set()
    rows = []
    while time.time() - t0 < seconds:
        d = fetch()
        for row in d.get("rows") or []:
            seq = row["seq"]
            if seq <= min_seq or seq in seen:
                continue
            seen.add(seq)
            rows.append(row)
        s = status_line(d)
        print("LIVE", json.dumps({k: s[k] for k in ("mode", "phase", "elapsed", "angle_err", "freq", "diag_hz", "viol", "samp")}), flush=True)
        time.sleep(0.8)
    return rows


def main():
    cmd = sys.argv[1] if len(sys.argv) > 1 else "snapshot"
    if cmd == "status":
        print(json.dumps(status_line(fetch()), ensure_ascii=False, indent=2))
        return
    if cmd == "snapshot":
        d = fetch()
        print(json.dumps(summarize(d.get("rows") or []), indent=2))
        return
    if cmd == "eval":
        seconds = float(sys.argv[2]) if len(sys.argv) > 2 else 80.0
        d, s = wait_task3(600, want_no_diag=True)
        min_seq = (d.get("latest") or {}).get("seq") or 0
        print("collecting", seconds, "s from seq>", min_seq, flush=True)
        rows = collect(seconds, min_seq=min_seq)
        print(json.dumps(summarize(rows), indent=2))
        return
    if cmd == "eval-now":
        seconds = float(sys.argv[2]) if len(sys.argv) > 2 else 40.0
        d = fetch()
        min_seq = (d.get("latest") or {}).get("seq") or 0
        rows = collect(seconds, min_seq=min_seq)
        print(json.dumps(summarize(rows), indent=2))
        return
    raise SystemExit("unknown command")


if __name__ == "__main__":
    main()
