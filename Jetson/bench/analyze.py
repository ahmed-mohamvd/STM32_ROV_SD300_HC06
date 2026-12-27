#!/usr/bin/env python3
"""Spike / noise / PID analysis for one ROV test session.

  python3 analyze.py ~/rov_logs/latest           (bridge session folder)
  python3 analyze.py path/rov_telemetry_X.csv    (old HC-06 console logs;
                                                  matching depth_debug_/yaw_debug_ used)
Writes <session>/analysis/report.md + PNG plots and prints the summary.

Questions it answers
  1. Are there spikes in depth (raw MS5837 ADC) / heading / attitude / gyro / accel?
  2. What do they line up with: thruster PWM changes, I2C errors, bus recovery,
     read failures, UART drops?
  3. Do they reach the PID (filter snap, D-term kick, output jump)?
  4. How is the depth loop behaving (step response, oscillation, D noise)?
"""

from __future__ import annotations

import argparse
import re
import sys
from pathlib import Path

import numpy as np
import pandas as pd

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

G = 9.80665


# ------------------------------------------------------------------ loading --
def _read(path: Path) -> pd.DataFrame:
    if not path.exists() or path.stat().st_size == 0:
        return pd.DataFrame()
    try:
        # on_bad_lines: a power cut (physical E-stop) can leave a half-written last row
        return pd.read_csv(path, on_bad_lines="skip")
    except (pd.errors.EmptyDataError, pd.errors.ParserError):
        return pd.DataFrame()


def _timebase(df: pd.DataFrame) -> pd.DataFrame:
    """tt = seconds on the host clock; use the STM32 ms tick where it is sane."""
    if df.empty:
        return df
    df = df.copy()
    for c in df.columns:
        if c not in ("kind", "text", "d"):
            df[c] = pd.to_numeric(df[c], errors="coerce")
    if "t" in df.columns and df["t"].notna().all() and (np.diff(df["t"].values) >= 0).all():
        offset = np.median(df["host_time"].values - df["t"].values / 1000.0)
        df["tt"] = df["t"] / 1000.0 + offset
    else:
        df["tt"] = df["host_time"]
    return df


def load_session(folder: Path) -> dict:
    d = {k: _read(folder / f"{k}.csv") for k in
         ("telemetry", "depth_raw", "imu_raw", "depth_pid", "motors", "events", "depth_dbg", "yaw_dbg")}
    for k in ("depth_raw", "imu_raw", "depth_pid", "motors", "depth_dbg", "yaw_dbg", "telemetry"):
        d[k] = _timebase(d[k])
    d["legacy"] = False
    return d


def load_legacy(tlm_path: Path) -> dict:
    """Old HC-06 console logs: rov_telemetry_X.csv (+ depth_debug_X / yaw_debug_X)."""
    stamp = tlm_path.stem.replace("rov_telemetry_", "")
    t = _read(tlm_path)
    out = {k: pd.DataFrame() for k in ("telemetry", "depth_raw", "imu_raw", "depth_pid", "motors", "events")}
    if t.empty:
        out["legacy"] = True
        return out
    host = pd.to_datetime(t["host_time"]).astype("int64") / 1e9
    valid = t["status_names"].astype(str).str.contains("DEPTH_VALID")
    out["depth_raw"] = pd.DataFrame({"host_time": host, "t": t["uptime_ms"],
                                     "z": (t["depth_m"] * 1000).round(), "ok": valid.astype(int)})
    out["imu_raw"] = pd.DataFrame({"host_time": host, "t": t["uptime_ms"], "h": t["yaw_deg"] * 100,
                                   "r": t["roll_deg"] * 100, "p": t["pitch_deg"] * 100,
                                   "ok": t["status_names"].astype(str).str.contains("ATTITUDE_VALID").astype(int)})
    dd = _read(tlm_path.with_name(f"depth_debug_{stamp}.csv"))
    yd = _read(tlm_path.with_name(f"yaw_debug_{stamp}.csv"))
    mot = []
    if not dd.empty:
        mot.append(pd.DataFrame({"host_time": pd.to_datetime(dd["host_time"]).astype("int64") / 1e9,
                                 **{f"m{i}": dd[f"m{i}"] for i in range(1, 5)}}))
    if not yd.empty:
        mot.append(pd.DataFrame({"host_time": pd.to_datetime(yd["host_time"]).astype("int64") / 1e9,
                                 **{f"m{i}": yd[f"m{i}"] for i in range(5, 9)}}))
    if mot:
        m = pd.concat(mot).sort_values("host_time")
        m = m.ffill().fillna(1500)
        out["motors"] = m
    out["yaw_dbg"] = pd.DataFrame()
    if not yd.empty and "error_deg" in yd:
        out["yaw_dbg"] = pd.DataFrame({"host_time": pd.to_datetime(yd["host_time"]).astype("int64") / 1e9,
                                       "y": yd["yaw_deg"] * 100, "e": yd["error_deg"] * 100,
                                       "u": yd["yaw_cmd_permille"], "a": yd["active"]})
    for k in ("depth_raw", "imu_raw", "motors", "yaw_dbg"):
        out[k] = _timebase(out[k])
    out["legacy"] = True
    return out


# ---------------------------------------------------------------- detection --
def hampel(x: np.ndarray, half: int = 3, k: float = 5.0, floor: float = 0.0):
    """Rolling-median outlier test. Returns (is_outlier, residual, threshold)."""
    s = pd.Series(x)
    med = s.rolling(2 * half + 1, center=True, min_periods=half + 1).median()
    mad = (s - med).abs().rolling(2 * half + 1, center=True, min_periods=half + 1).median()
    sigma_global = 1.4826 * np.nanmedian(np.abs(x - med))
    thr = np.maximum(k * 1.4826 * mad.fillna(0).values, max(k * sigma_global, floor))
    resid = (s - med).values
    return np.abs(resid) > thr, resid, thr


def group_events(idx: np.ndarray, max_gap: int = 2):
    groups, cur = [], []
    for i in idx:
        if cur and i - cur[-1] > max_gap:
            groups.append(cur)
            cur = []
        cur.append(i)
    if cur:
        groups.append(cur)
    return groups


def motor_activity(motors: pd.DataFrame, cols):
    """Interpolatable arrays: mean |pwm-1500| and |d pwm| per sample for given motors."""
    if motors.empty or not all(c in motors for c in cols):
        return None
    m = motors[cols].astype(float).values
    level = np.abs(m - 1500).mean(axis=1)
    change = np.r_[0, np.abs(np.diff(m, axis=0)).max(axis=1)]
    return motors["tt"].values, level, change


def window_max(tt_src, val, t0, half=0.3):
    if tt_src is None or len(tt_src) == 0:
        return np.nan
    sel = (tt_src >= t0 - half) & (tt_src <= t0 + half)
    return float(val[sel].max()) if sel.any() else np.nan


# ----------------------------------------------------------------- analysis --
def analyze(d: dict, out: Path, title: str) -> str:
    out.mkdir(parents=True, exist_ok=True)
    R = [f"# ROV session analysis: {title}", ""]
    findings, recs = [], []
    rd, ri, rp, mot = d["depth_raw"], d["imu_raw"], d["depth_pid"], d["motors"]
    t0 = min([df["tt"].min() for df in (rd, ri, rp, mot) if not df.empty and "tt" in df] or [0])
    vert = motor_activity(mot, ["m1", "m2", "m3", "m4"])
    horz = motor_activity(mot, ["m5", "m6", "m7", "m8"])

    # ---------------- 1. data health
    R += ["## 1. Data health", ""]
    if not rd.empty:
        dt = np.diff(rd["t"].values) if "t" in rd else np.array([])
        R.append(f"- depth reads: {len(rd)}  median period {np.median(dt):.0f} ms" if len(dt) else f"- depth rows: {len(rd)}")
        gaps = int((dt > 250).sum()) if len(dt) else 0
        fails = int((rd["ok"] != 1).sum()) if "ok" in rd else 0
        R.append(f"- depth read failures (ok=0): {fails}; gaps >250 ms: {gaps}"
                 + (f" (longest {dt.max():.0f} ms)" if len(dt) else ""))
        if "e" in rd and rd["e"].notna().any():
            R.append(f"- I2C3 error counter +{int(rd['e'].max() - rd['e'].min())}, bus recoveries "
                     f"+{int(rd['rc'].max() - rd['rc'].min())}, UART RX errors +{int(rd['ue'].max() - rd['ue'].min())}, "
                     f"stream drops {int(rd['dr'].max())}")
            if rd["rc"].max() > rd["rc"].min():
                findings.append("I2C3 bus (depth sensor) needed recovery during the run -> electrical noise on SDA/SCL.")
            if rd["dr"].max() > 0:
                findings.append(f"Raw stream dropped {int(rd['dr'].max())} records (UART too busy) - analysis has holes.")
        if fails:
            findings.append(f"{fails} depth reads failed outright (PID sees stale data / failsafe).")
    else:
        R.append("- no depth samples")
    if not ri.empty and "t" in ri:
        dti = np.diff(ri["t"].values)
        if len(dti):
            R.append(f"- IMU reads: {len(ri)}  median period {np.median(dti):.0f} ms, gaps >60 ms: {int((dti > 60).sum())}, "
                     f"failed reads: {int((ri['ok'] != 1).sum())}")
    R.append("")

    # ---------------- 2. depth spikes
    R += ["## 2. Depth spikes (raw MS5837)", ""]
    spike_rows = []
    good = rd[rd.get("ok", 1) == 1].reset_index(drop=True) if not rd.empty else rd
    if len(good) > 20:
        z = good["z"].values.astype(float)
        out_z, resid, thr = hampel(z, half=3, k=5.0, floor=20.0)  # mm
        d1_out = np.zeros(len(z), bool)
        d2_out = np.zeros(len(z), bool)
        if "d1" in good and good["d1"].notna().all():
            d1_out, _, _ = hampel(good["d1"].values.astype(float), 3, 5.0, 0)
            d2_out, _, _ = hampel(good["d2"].values.astype(float), 3, 6.0, 0)
        noise = 1.4826 * np.nanmedian(np.abs(resid))
        R.append(f"- noise (robust sigma of residual to 7-sample median): **{noise:.1f} mm**")
        groups = group_events(np.where(out_z)[0], max_gap=1)
        for g in groups:
            i = g[int(np.argmax(np.abs(resid[g])))]
            tt = good["tt"].iloc[i]
            width = len(g)
            back = (i + 3 < len(z)) and abs(z[min(i + 3, len(z) - 1)] - (z[i] - resid[i])) < thr[i]
            kind = "isolated" if (width <= 2 and back) else "step/burst"
            ctx = []
            if vert is not None:
                vl = window_max(vert[0], vert[1], tt)
                vc = window_max(vert[0], vert[2], tt)
                ctx.append(f"vert PWM level {vl:.0f}us chg {vc:.0f}us")
            if "e" in rd:
                near = rd[(rd["tt"] > tt - 0.5) & (rd["tt"] < tt + 0.5)]
                if len(near) and (near["e"].max() > near["e"].min() or (near["ok"] != 1).any()):
                    ctx.append("I2C error/failed read nearby")
            if d2_out[i]:
                ctx.append("D2(temp ADC) also jumped -> corrupted conversion")
            elif d1_out[i]:
                ctx.append("only D1 jumped -> pressure ADC spike")
            snapped = ""
            if not rp.empty:
                near = rp[(rp["tt"] > tt - 0.15) & (rp["tt"] < tt + 0.25)]
                if len(near):
                    if (near["fl"].fillna(0).astype(int) & 1).any():
                        snapped = "PID filter SNAPPED to it"
                    du = near["u"].max() - near["u"].min()
                    snapped += f" (u swing {du:.0f} permille)"
            spike_rows.append(dict(t=tt - t0, dz_mm=resid[i], width=width, kind=kind,
                                   context="; ".join(ctx), pid=snapped.strip()))
        R.append(f"- spikes found: **{len(spike_rows)}** "
                 f"({sum(r['kind'] == 'isolated' for r in spike_rows)} isolated, "
                 f"{sum(r['kind'] != 'isolated' for r in spike_rows)} step/burst)")
        if spike_rows:
            R += ["", "| t [s] | size [mm] | width | type | context | effect on PID |", "|---|---|---|---|---|---|"]
            for r in spike_rows[:40]:
                R.append(f"| {r['t']:.2f} | {r['dz_mm']:+.0f} | {r['width']} | {r['kind']} | {r['context']} | {r['pid']} |")
            if len(spike_rows) > 40:
                R.append(f"| ... | {len(spike_rows) - 40} more | | | | |")
            nsnap = sum("SNAPPED" in r["pid"] for r in spike_rows)
            findings.append(f"{len(spike_rows)} depth spikes, biggest {max(abs(r['dz_mm']) for r in spike_rows):.0f} mm"
                            + (f"; {nsnap} went straight into the PID (filter snap)" if nsnap else ""))
            if nsnap:
                recs.append("Depth spikes >= 12 cm bypass the Kalman filter (MEASUREMENT_JUMP snap in "
                            "depth_controller.c) and hit P directly. Add a median-of-3 / reject-once-then-accept "
                            "gate before DepthController_Update instead of snapping.")
        # motors on vs off noise
        if vert is not None and len(good) > 50:
            lvl = np.interp(good["tt"].values, vert[0], vert[1])
            on = lvl > 30
            if on.sum() > 20 and (~on).sum() > 20:
                s_on = 1.4826 * np.nanmedian(np.abs(resid[on]))
                s_off = 1.4826 * np.nanmedian(np.abs(resid[~on]))
                rate_on = out_z[on].mean() * 100
                rate_off = out_z[~on].mean() * 100
                R.append(f"- noise with vertical thrusters ON {s_on:.1f} mm vs OFF {s_off:.1f} mm; "
                         f"spike rate ON {rate_on:.2f}% vs OFF {rate_off:.2f}% of samples")
                n_on_spk = int(out_z[on].sum())
                rate_test = ((~on).sum() >= 200 and n_on_spk >= 3
                             and rate_on > 3 * max(rate_off, 0.05))
                if s_on > 1.5 * s_off or rate_test:
                    findings.append(f"Depth noise/spikes rise when vertical thrusters run "
                                    f"({s_on:.1f} vs {s_off:.1f} mm) -> thruster flow/pressure or ESC electrical noise.")
                    recs.append("Thruster-correlated depth noise: route the MS5837 I2C cable away from ESC/motor "
                                "wires, twisted pair SDA/SCL with GND, 100 nF + 10 uF at the sensor, stronger pull-ups "
                                "(2.2-4.7k). If it is flow (sensor port near a thruster), move/shield the port.")
    else:
        R.append("- not enough good depth samples")
    R.append("")

    # ---------------- 3. IMU
    R += ["## 3. IMU (BNO055)", ""]
    gi = ri[ri.get("ok", 1) == 1].reset_index(drop=True) if not ri.empty else ri
    jumps = []
    if len(gi) > 20:
        h = gi["h"].values / 100.0
        dh = (np.diff(h) + 180) % 360 - 180
        tdt = np.maximum(np.diff(gi["t"].values) / 1000.0, 1e-3) if "t" in gi else np.full(len(dh), 0.1)
        has_gyro = "gz" in gi and gi["gz"].notna().all() and (gi["gz"] != 0).any()
        gyro_deg = np.abs(gi["gz"].values[1:] / 16.0) * tdt if has_gyro else np.zeros(len(dh))
        jump = (np.abs(dh) > 8) & (np.abs(dh) > 3 * gyro_deg + 3) if has_gyro else np.abs(dh) > 15
        last_i, last_sign = -10, 0
        for i in np.where(jump)[0]:
            # a spike shows up as jump + jump back: count it once
            if i - last_i <= 3 and np.sign(dh[i]) == -last_sign:
                last_i, last_sign = -10, 0
                continue
            last_i, last_sign = i, np.sign(dh[i])
            tt = gi["tt"].iloc[i + 1]
            hl = window_max(horz[0], horz[1], tt) if horz is not None else np.nan
            hc = window_max(horz[0], horz[2], tt) if horz is not None else np.nan
            jumps.append(dict(t=tt - t0, dh=dh[i], gyro=gyro_deg[i], hlevel=hl, hchg=hc,
                              calib=int(gi["c"].iloc[i + 1]) if "c" in gi else -1))
        R.append(f"- heading jumps not explained by the gyro: **{len(jumps)}**"
                 + ("" if has_gyro else " (no gyro in these logs: plain >15 deg/sample jumps)"))
        if jumps:
            R += ["", "| t [s] | jump [deg] | gyro saw | horiz PWM level | horiz PWM change | calib |", "|---|---|---|---|---|---|"]
            for j in jumps[:30]:
                R.append(f"| {j['t']:.2f} | {j['dh']:+.1f} | {j['gyro']:.1f} | {j['hlevel']:.0f} | {j['hchg']:.0f} | 0x{j['calib']:02X} |")
            with_motor = sum((j["hchg"] > 20) or (j["hlevel"] > 30) for j in jumps if not np.isnan(j["hlevel"]))
            findings.append(f"{len(jumps)} heading jumps the gyro did not see ({with_motor} while horizontal thrusters active)"
                            " -> magnetometer disturbance or fusion re-alignment.")
        for name, col in (("roll", "r"), ("pitch", "p")):
            dv = np.abs(np.diff(gi[col].values / 100.0))
            n = int((dv > 8).sum())
            if n:
                findings.append(f"{n} {name} jumps >8 deg in one IMU sample.")
            R.append(f"- {name}: robust sigma of step {1.4826 * np.median(dv):.2f} deg, jumps >8 deg: {n}")
        if "c" in gi:
            c = gi["c"].astype(int).values
            parts = {n: ((c >> s) & 3) for n, s in (("sys", 6), ("gyr", 4), ("acc", 2), ("mag", 0))}
            R.append("- calibration (0..3) share of time: " + ", ".join(
                f"{n}: " + "/".join(f"{(v == k).mean() * 100:.0f}" for k in range(4)) for n, v in parts.items()))
            if (parts["mag"] < 2).mean() > 0.5 or (parts["sys"] < 2).mean() > 0.5:
                findings.append(f"BNO055 mostly uncalibrated (mag<2 {((parts['mag'] < 2).mean() * 100):.0f}% , "
                                f"sys<2 {((parts['sys'] < 2).mean() * 100):.0f}% of samples): heading can step at any time.")
                recs.append("Calibrate the BNO055 before each run (slow figure-8 + rotate on each axis until "
                            "mag=3, sys=3) and store/restore the offsets in firmware; or run yaw-hold in IMUPLUS "
                            "mode (gyro+accel, no mag) for short pool runs so thruster magnetic fields cannot "
                            "pull the heading.")
        if has_gyro and {"mx", "my", "mz"} <= set(gi.columns):
            B = np.sqrt((gi[["mx", "my", "mz"]].values.astype(float) ** 2).sum(axis=1)) / 16.0
            R.append(f"- magnetic field |B|: median {np.median(B):.1f} uT, robust spread {1.4826 * np.median(np.abs(B - np.median(B))):.1f} uT")
            if horz is not None:
                lvl = np.interp(gi["tt"].values, horz[0], horz[1])
                on = lvl > 30
                if on.sum() > 20 and (~on).sum() > 20:
                    b_on, b_off = np.median(B[on]), np.median(B[~on])
                    R.append(f"- |B| with horizontal thrusters ON {b_on:.1f} uT vs OFF {b_off:.1f} uT")
                    if abs(b_on - b_off) > 3:
                        findings.append(f"Thrusters change the magnetic field at the IMU by {b_on - b_off:+.1f} uT -> heading error source.")
            A = np.sqrt((gi[["ax", "ay", "az"]].values.astype(float) ** 2).sum(axis=1)) / 100.0
            ao, _, _ = hampel(A, 3, 6.0, 0.5)
            gz = gi["gz"].values / 16.0
            go, _, _ = hampel(gz, 3, 6.0, 5.0)
            R.append(f"- accel |a| spikes (>0.5 m/s2 off local median): {int(ao.sum())}; gyro-z spikes (>5 dps): {int(go.sum())}")
            if ao.sum() > max(3, 0.01 * len(A)):
                findings.append(f"{int(ao.sum())} accelerometer spikes (vibration / knocks).")
    else:
        R.append("- not enough IMU samples")
    R.append("")

    # ---------------- 4. depth PID
    R += ["## 4. Depth PID behaviour", ""]
    if len(rp) > 20:
        for c in ("P", "I", "D", "u"):
            R.append(f"- {c}: mean {rp[c].mean():+.0f}, sd {rp[c].std():.0f}, min {rp[c].min():+.0f}, max {rp[c].max():+.0f} permille")
        fl = rp["fl"].fillna(0).astype(int)
        R.append(f"- filter snaps: {int((fl & 1).astype(bool).sum())}, failsafe samples: {int((fl & 2).astype(bool).sum())}, "
                 f"over-depth cutoff samples: {int((fl & 4).astype(bool).sum())}, rejected: {int((fl & 8).astype(bool).sum())}")
        sat = (rp["u"].abs() >= 990).mean() * 100
        R.append(f"- output saturated (|u|>=990) {sat:.0f}% of updates")
        hold = rp[(rp["sp"] - rp["f"]).abs() < 100]
        if len(hold) > 20 and hold["P"].std() > 0:
            ratio = hold["D"].std() / max(hold["P"].std(), 1)
            R.append(f"- while holding (|err|<10 cm): sd(D)/sd(P) = {ratio:.2f}")
            if ratio > 1.5:
                findings.append(f"D term is noisier than P while holding (ratio {ratio:.1f}): Kd is amplifying sensor noise.")
                recs.append("Lower Kd (e.g. -30%) or lower APP_DEPTH_HOLD_KN (derivative filter) to ~5 rad/s.")
        # setpoint steps
        sp = rp["sp"].values
        steps = np.where(np.abs(np.diff(sp)) >= 50)[0] + 1
        segs = list(steps) + [len(rp)]
        R.append(f"- setpoint changes: {len(steps)}")
        start = 0
        for k, s in enumerate(steps):
            end = segs[k + 1]
            seg = rp.iloc[s:end]
            if len(seg) < 20:
                continue
            old, new = sp[s - 1], sp[s]
            z = seg["f"].values.astype(float)
            tt = seg["tt"].values - seg["tt"].values[0]
            step = new - old
            prog = (z - old) / step
            try:
                t10 = tt[np.argmax(prog >= 0.1)]
                t90 = tt[np.argmax(prog >= 0.9)] if (prog >= 0.9).any() else np.nan
            except ValueError:
                t10 = t90 = np.nan
            over = max(0.0, (prog.max() - 1) * 100)
            inband = np.abs(z - new) <= 50
            settle = np.nan
            for i in range(len(inband)):
                if inband[i:].all():
                    settle = tt[i]
                    break
            tail = z[int(len(z) * 0.7):]
            err = new - z
            zc = np.where(np.diff(np.sign(err - err.mean())) != 0)[0]
            period = 2 * np.median(np.diff(tt[zc])) if len(zc) > 3 else np.nan
            R.append(f"  - step {old / 1000:.2f} -> {new / 1000:.2f} m: rise(10-90%) {t90 - t10:.1f}s, overshoot {over:.0f}%, "
                     f"settle(+-5cm) {settle:.1f}s, final error {np.mean(new - tail):+.0f} mm, "
                     f"tail sd {np.std(tail):.0f} mm, oscillation period {period:.1f}s")
            if over > 25:
                recs.append(f"Step {old / 1000:.2f}->{new / 1000:.2f} m overshoots {over:.0f}%: raise Kd ~20% or lower Kp ~20%.")
            if np.isnan(settle) and np.std(tail) > 40 and not np.isnan(period):
                findings.append(f"Depth keeps oscillating (period {period:.1f}s, sd {np.std(tail):.0f} mm) after the step.")
                recs.append("Sustained oscillation: lower Kp ~25%, keep Kd; if period is short (<2 s) check slew/deadband.")
            if abs(np.mean(new - tail)) > 60 and not np.isnan(settle):
                recs.append("Steady offset remains: raise Ki a little or adjust dtune hover bias.")
            start = s
    else:
        R.append("- no RP (depth-PID) lines: depth hold was not active or firmware without raw stream")
    R.append("")

    # ---------------- 4b. yaw hold
    R += ["## 4b. Yaw (heading) hold", ""]
    yd = d.get("yaw_dbg", pd.DataFrame())
    act = yd[pd.to_numeric(yd["a"], errors="coerce") == 1] if (not yd.empty and "a" in yd) else pd.DataFrame()
    if len(act) > 20:
        e = act["e"].astype(float).values / 100.0          # deg
        u = act["u"].astype(float).values
        tt = act["tt"].values
        dur = tt[-1] - tt[0]
        within = (np.abs(e) <= 5).mean() * 100
        tail = e[int(len(e) * 0.3):]                       # skip the first 30 % (initial capture)
        zc = np.where(np.diff(np.sign(tail - tail.mean())) != 0)[0]
        ttail = tt[int(len(e) * 0.3):]
        period = 2 * np.median(np.diff(ttail[zc])) if len(zc) > 3 else np.nan
        sat = (np.abs(u) >= 990).mean() * 100
        R.append(f"- active {dur:.0f} s, {len(act)} samples")
        R.append(f"- heading error: mean {e.mean():+.1f} deg, sd {e.std():.1f}, max |e| {np.abs(e).max():.1f} deg, "
                 f"within +-5 deg {within:.0f}% of the time")
        R.append(f"- after capture: sd {tail.std():.1f} deg, weave period {period:.1f} s")
        R.append(f"- yaw output: mean |u| {np.abs(u).mean():.0f} permille, saturated {sat:.0f}%")
        if np.abs(e).max() > 20 and within < 50:
            findings.append(f"Yaw hold is poor: only {within:.0f}% of the time within +-5 deg (max {np.abs(e).max():.0f} deg).")
        if tail.std() > 4:
            per = f", period {period:.1f} s" if not np.isnan(period) else ""
            findings.append(f"Heading weaves / wanders (sd {tail.std():.1f} deg{per}).")
            recs.append("Yaw weaving: lower yaw Kp ~25% or add a little yaw Kd.")
        elif abs(tail.mean()) > 3 and tail.std() < 3:
            recs.append(f"Yaw holds steady but {tail.mean():+.1f} deg off: raise yaw Kp ~30% (or add a small Ki).")
        elif within > 90:
            R.append("- yaw hold looks good (>90% within +-5 deg)")
        if sat > 30:
            recs.append(f"Yaw output saturated {sat:.0f}% of the time: Kp too high, or the error sign is wrong (check `yawdir`).")
        if np.corrcoef(e[:-1], np.diff(e))[0, 1] > 0.3 if len(e) > 10 else False:
            findings.append("Heading error tends to GROW while yaw hold is active: correction may be the wrong way (check `yawdir`).")
    else:
        R.append("- yaw hold was not active in this session")
    R.append("")

    # ---------------- plots
    plots = make_plots(d, out, t0, spike_rows, jumps)
    R += ["## 5. Plots", ""] + [f"![{p.stem}]({p.name})" for p in plots] + [""]

    # ---------------- summary first
    summary = ["## Summary", ""] + ([f"- {f}" for f in findings] or ["- No spikes or anomalies above threshold."])
    if recs:
        summary += ["", "### Suggested next steps", ""] + [f"- {r}" for r in dict.fromkeys(recs)]
    if d.get("legacy"):
        summary += ["", "_Old HC-06 log: depth is the 10 Hz telemetry value, no raw ADC / gyro / PID internals._"]
    text = "\n".join(R[:2] + summary + [""] + R[2:])
    (out / "report.md").write_text(text)
    return text


def make_plots(d, out: Path, t0: float, spikes, jumps):
    rd, ri, rp, mot = d["depth_raw"], d["imu_raw"], d["depth_pid"], d["motors"]
    files = []
    # depth overview
    if not rd.empty:
        fig, ax = plt.subplots(3, 1, figsize=(13, 9), sharex=True)
        good = rd[rd.get("ok", 1) == 1]
        ax[0].plot(good["tt"] - t0, good["z"] / 1000, lw=0.8, label="raw depth z")
        if not rp.empty:
            ax[0].plot(rp["tt"] - t0, rp["f"] / 1000, lw=1.2, label="filtered (PID input)")
            ax[0].step(rp["tt"] - t0, rp["sp"] / 1000, where="post", lw=1, ls="--", label="setpoint")
        bad = rd[rd.get("ok", 1) != 1]
        if len(bad):
            ax[0].plot(bad["tt"] - t0, np.zeros(len(bad)), "kx", label="read failed")
        for s in spikes:
            ax[0].axvline(s["t"], color="r", alpha=0.3)
        ax[0].invert_yaxis()
        ax[0].set_ylabel("depth [m] (down)")
        ax[0].legend(loc="upper right", fontsize=8)
        ax[0].set_title("Depth: raw vs filtered (red lines = detected spikes)")
        if "d1" in good and good["d1"].notna().any():
            ax[1].plot(good["tt"] - t0, good["d1"] - good["d1"].median(), lw=0.7, label="D1 raw pressure ADC (minus median)")
            ax[1].legend(loc="upper right", fontsize=8)
            ax[1].set_ylabel("ADC counts")
        if not mot.empty:
            for c in ("m1", "m2", "m3", "m4"):
                if c in mot:
                    ax[2].plot(mot["tt"] - t0, mot[c], lw=0.7, label=c)
            ax[2].legend(loc="upper right", fontsize=8, ncol=4)
            ax[2].set_ylabel("vertical PWM [us]")
        ax[2].set_xlabel("time [s]")
        fig.tight_layout()
        files.append(out / "depth_overview.png")
        fig.savefig(files[-1], dpi=110)
        plt.close(fig)
    if len(rp) > 5:
        fig, ax = plt.subplots(figsize=(13, 4))
        for c in ("P", "I", "D", "u"):
            ax.plot(rp["tt"] - t0, rp[c], lw=1.4 if c == "u" else 0.8, label=c)
        sn = rp[(rp["fl"].fillna(0).astype(int) & 1) == 1]
        if len(sn):
            ax.plot(sn["tt"] - t0, sn["u"], "r^", label="filter snap")
        ax.axhline(0, color="k", lw=0.5)
        ax.set_ylabel("permille")
        ax.set_xlabel("time [s]")
        ax.set_title("Depth PID terms (u = output after slew; + = push down)")
        ax.legend(fontsize=8, ncol=5)
        fig.tight_layout()
        files.append(out / "depth_pid.png")
        fig.savefig(files[-1], dpi=110)
        plt.close(fig)
    if not ri.empty:
        has_raw = "gz" in ri and ri["gz"].notna().any()
        n = 3 if has_raw else 1
        fig, ax = plt.subplots(n, 1, figsize=(13, 3 * n + 1), sharex=True)
        ax = np.atleast_1d(ax)
        g = ri[ri.get("ok", 1) == 1]
        ax[0].plot(g["tt"] - t0, g["h"] / 100, lw=0.8, label="heading")
        ax[0].plot(g["tt"] - t0, g["r"] / 100, lw=0.8, label="roll")
        ax[0].plot(g["tt"] - t0, g["p"] / 100, lw=0.8, label="pitch")
        for j in jumps:
            ax[0].axvline(j["t"], color="r", alpha=0.3)
        ax[0].set_ylabel("deg")
        ax[0].legend(fontsize=8, loc="upper right")
        ax[0].set_title("IMU (red lines = heading jumps the gyro did not see)")
        if has_raw:
            ax[1].plot(g["tt"] - t0, g["gz"] / 16, lw=0.7, label="gyro z [dps]")
            B = np.sqrt((g[["mx", "my", "mz"]].values.astype(float) ** 2).sum(axis=1)) / 16
            ax1b = ax[1].twinx()
            ax1b.plot(g["tt"] - t0, B, color="tab:red", lw=0.7, label="|B| [uT]")
            ax1b.set_ylabel("|B| uT", color="tab:red")
            ax[1].legend(fontsize=8, loc="upper left")
            if not mot.empty:
                for c in ("m5", "m6", "m7", "m8"):
                    if c in mot:
                        ax[2].plot(mot["tt"] - t0, mot[c], lw=0.7, label=c)
                ax[2].legend(fontsize=8, ncol=4, loc="upper right")
                ax[2].set_ylabel("horizontal PWM")
        ax[-1].set_xlabel("time [s]")
        fig.tight_layout()
        files.append(out / "imu_overview.png")
        fig.savefig(files[-1], dpi=110)
        plt.close(fig)
    # zoom on the biggest depth spikes
    top = sorted(spikes, key=lambda s: -abs(s["dz_mm"]))[:6]
    if top and not rd.empty:
        fig, axs = plt.subplots(len(top), 1, figsize=(11, 2.3 * len(top)))
        axs = np.atleast_1d(axs)
        for a, s in zip(axs, top):
            w = rd[(rd["tt"] - t0 > s["t"] - 1.5) & (rd["tt"] - t0 < s["t"] + 1.5)]
            a.plot(w["tt"] - t0, w["z"], "o-", ms=3, lw=0.8, label="z mm")
            if not rp.empty:
                wp = rp[(rp["tt"] - t0 > s["t"] - 1.5) & (rp["tt"] - t0 < s["t"] + 1.5)]
                a.plot(wp["tt"] - t0, wp["f"], "-", lw=1, label="filtered")
                ab = a.twinx()
                ab.plot(wp["tt"] - t0, wp["u"], "g-", lw=0.8)
                ab.set_ylabel("u", color="g")
            a.axvline(s["t"], color="r", alpha=0.4)
            a.set_title(f"spike {s['dz_mm']:+.0f} mm at {s['t']:.2f}s  {s['context']}", fontsize=8)
            a.legend(fontsize=7, loc="upper left")
        fig.tight_layout()
        files.append(out / "depth_spike_zoom.png")
        fig.savefig(files[-1], dpi=110)
        plt.close(fig)
    return files


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("target", type=Path, help="session folder or old rov_telemetry_*.csv")
    args = ap.parse_args()
    target = args.target.expanduser().resolve()
    if target.is_file() and target.name.startswith("rov_telemetry_"):
        data = load_legacy(target)
        out = target.parent / "analysis" / target.stem
        title = target.name
    elif target.is_dir() and (target / "depth_raw.csv").exists():
        data = load_session(target)
        out = target / "analysis"
        title = target.name
    else:
        print("give a bridge session folder (~/rov_logs/<session>) or an old rov_telemetry_*.csv")
        return 2
    text = analyze(data, out, title)
    print(text)
    print(f"\nreport + plots: {out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
