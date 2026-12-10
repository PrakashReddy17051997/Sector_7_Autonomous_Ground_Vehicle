#!/usr/bin/env python3
"""
battery_motion_report.py - every CAS Box .bin log -> one Excel report:
which test drives failed to move, where (route leg, time) and why, and whether the
rover battery voltage explains it.

Decodes the .bin files directly (CASLOG v1..v4), no analyze_log.py needed.
  python3 battery_motion_report.py [log folder] [-o report.xlsx] [--rover-map rovers.csv]

Motion (same method for every log, 0.25 s records, 1 s window):
  * LiDAR: median |change| of the 90-point scan after undoing the rotation the IMU measured.
    Standing still this is ~1-4 cm, driving 10-30+ cm.  moving if >= SCAN_MIN_CM
  * IMU:   moving if |yaw change| >= YAW_MIN_DEG in the window
  * stalled: drive command for the whole window, LiDAR working, neither LiDAR nor IMU sees
    motion, for at least STALL_MIN_S (so the 2 s soft start is not counted)
Why a stall happened (first rule that matches):
  safety_stop        SafetyGuard code != 0
  link_problem       rover round trip 0 or > 300 ms (v2+ logs)
  pivot_blocked      left/right wheels commanded in opposite directions (turn on the spot)
  low_command        mean |out| < 0.20  (too weak to break away on the ground)
  no_motion_cmd_ok   strong straight/curve command, link ok, no safety stop, still no motion
                     -> the only class a weak battery, motor or gearbox can explain
Voltage: RoverLink reads the battery only while stopped -> "resting voltage" (last reading).
Distance: localiser track (lp_x/lp_y) from the existing analyze_log CSV if there is one,
otherwise a rough LiDAR odometry estimate (reads ~25 % low) - see the distance_source column.
"""
import argparse, glob, math, os, re, struct, sys
from datetime import datetime
import numpy as np
import pandas as pd

CMD_MIN, CMD_WEAK = 0.10, 0.20
SCAN_MIN_CM, YAW_MIN_DEG, WIN = 5.0, 2.0, 4          # WIN records = 1 s
STALL_MIN_S, EVENT_MIN_S, RTT_MAX = 1.0, 2.0, 300
FAIL_SHARE, FAIL_LONGEST_S = 0.20, 10.0
LOW_V = 11.9

# rover per log number, from the team timeline (file dates); override with --rover-map
def rover_for(num):
    if num is None: return "?"
    if 2 <= num <= 11: return "7 or 4 (Oct, unclear)"
    if 12 <= num <= 29: return "4"
    if 30 <= num <= 49: return "7"
    if num >= 50: return "10"
    return "?"

REASON = {
    "no_motion_cmd_ok": "Strong drive command, link OK, no safety stop - rover did not move "
                        "(power / motor / gearbox / traction)",
    "pivot_blocked": "Turn on the spot (wheels opposite) - rover did not rotate "
                     "(traction / gearbox, known rover-7 issue)",
    "low_command": "Command below 0.20 - too weak to break away on the ground",
    "safety_stop": "SafetyGuard stopped it (obstacle / fall prevention)",
    "link_problem": "Wi-Fi link to the rover lost or slow (commands not arriving)",
}

def wrap(x): return (x + 180.0) % 360.0 - 180.0

def decode(path):
    b = open(path, "rb").read()
    magic, ver, lp, rs, per, _ = struct.unpack("<6sBBHHI", b[:16])
    if magic != b"CASLOG": raise ValueError("not a CASLOG file")
    n = (len(b) - 16) // rs
    a = np.frombuffer(b[16:16 + n * rs], dtype=np.uint8).reshape(n, rs)
    u16 = lambda o: a[:, o:o + 2].copy().view("<u2").ravel().astype(float)
    i16 = lambda o: a[:, o:o + 2].copy().view("<i2").ravel().astype(float)
    i8 = lambda o: a[:, o].view(np.int8).astype(float)
    ms = a[:, 0:4].copy().view("<u4").ravel().astype(float)
    d = pd.DataFrame({
        "t": (ms - ms[0]) / 1000, "lidar_flag": (a[:, 15] & 4) > 0, "yaw": i16(16) / 100,
        "cmd_l": i8(24) / 200, "cmd_r": i8(25) / 200, "out_l": i8(26) / 200, "out_r": i8(27) / 200,
        "safety": a[:, 28], "rtt": a[:, 29] * 10.0 if ver >= 2 else np.full(n, 50.0),
        "batt": u16(30) / 100, "us_front": u16(32)})
    d["leg"] = a[:, rs - 1] if ver in (2, 3) else (a[:, 223] if ver >= 4 else 0)
    L = a[:, 42:42 + 2 * lp].copy().view("<u2").reshape(n, lp).astype(float)
    L[L <= 0] = np.nan
    return d, L, ver

def scan_motion(d, L):
    n, lp = L.shape
    yaw = d["yaw"].to_numpy()
    chg = np.full(n, np.nan); fwd = np.full(n, np.nan); nval = np.zeros(n)
    front = np.r_[lp - 4:lp, 0:5]; back = np.r_[lp // 2 - 4:lp // 2 + 5]
    for i in range(WIN, n):
        s = int(round(wrap(yaw[i] - yaw[i - WIN]) / (360 / lp)))
        dd = L[i] - np.roll(L[i - WIN], s)
        ok = np.isfinite(dd); nval[i] = ok.sum()
        if nval[i] >= 15:
            chg[i] = np.median(np.abs(dd[ok]))
            f = np.r_[-dd[front], dd[back]]; f = f[np.isfinite(f) & (np.abs(f) < 60)]
            if len(f) >= 3: fwd[i] = np.median(f) / 100
    dyaw = np.full(n, np.nan); dyaw[WIN:] = np.abs(wrap(yaw[WIN:] - yaw[:-WIN]))
    return chg, dyaw, fwd, nval

def lp_distance(csv_path):
    try:
        c = pd.read_csv(csv_path, usecols=["lp_x", "lp_y", "located"])
    except Exception:
        return None
    st = np.hypot(c["lp_x"].diff(), c["lp_y"].diff())
    ok = (c["located"] == 1) & (c["located"].shift(1) == 1) & (st <= 0.5)
    return float(st[ok].sum())

def analyse(path, rover):
    d, L, ver = decode(path)
    n = len(d)
    dt = np.diff(d["t"].to_numpy(), prepend=d["t"].iloc[0]); dt[0] = 0.25
    dt = np.clip(dt, 0, 1.0)
    out = (d["out_l"].abs() + d["out_r"].abs()) / 2
    drive = ((d["out_l"].abs() >= CMD_MIN) | (d["out_r"].abs() >= CMD_MIN)).to_numpy()
    chg, dyaw, fwd, nval = scan_motion(d, L)
    lidar_ok = d["lidar_flag"].to_numpy() & (nval >= 15)
    moving = (np.nan_to_num(chg) >= SCAN_MIN_CM) | (np.nan_to_num(dyaw) >= YAW_MIN_DEG)
    drive_win = pd.Series(drive).rolling(WIN + 1, min_periods=WIN + 1).min().fillna(0).astype(bool).to_numpy()
    cand = drive_win & lidar_ok & ~moving
    k = int(round(STALL_MIN_S / 0.25))
    stalled = pd.Series(cand.astype(int)).rolling(k, min_periods=k).min().fillna(0).astype(bool).to_numpy()
    pivot = (np.sign(d["out_l"]) * np.sign(d["out_r"]) < 0).to_numpy() & drive
    rtt = d["rtt"].to_numpy()
    cause = np.select([~stalled, d["safety"].to_numpy() != 0, (rtt <= 0) | (rtt > RTT_MAX), pivot,
                       out.to_numpy() < CMD_WEAK],
                      ["", "safety_stop", "link_problem", "pivot_blocked", "low_command"],
                      default="no_motion_cmd_ok")
    rest = d["batt"].where(d["batt"] > 0).ffill().to_numpy()

    # stall events (stalled runs, gaps <= 0.5 s merged)
    ev = []
    idx = np.flatnonzero(stalled)
    if len(idx):
        groups = np.split(idx, np.flatnonzero(np.diff(idx) > 3) + 1)
        for g in groups:
            dur = dt[g].sum() + STALL_MIN_S
            if dur < EVENT_MIN_S: continue
            cs = pd.Series(cause[g]).value_counts()
            ev.append({"t_start_s": round(d["t"].iloc[g[0]] - STALL_MIN_S, 1), "duration_s": round(dur, 1),
                       "route_leg": int(d["leg"].iloc[g[0]]),
                       "resting_batt_v": round(rest[g[0]], 2) if np.isfinite(rest[g[0]]) else None,
                       "mean_cmd": round(float(out.iloc[g].mean()), 2),
                       "out_l": round(float(d["out_l"].iloc[g].mean()), 2),
                       "out_r": round(float(d["out_r"].iloc[g].mean()), 2),
                       "front_us_cm": int(d["us_front"].iloc[g].min()),
                       "cause": cs.index[0], "why": REASON[cs.index[0]]})

    drive_s = float(dt[drive].sum())
    judged_s = float(dt[drive & lidar_ok].sum())
    stall_s = float(dt[stalled].sum())
    by_cause = pd.Series(dt[stalled]).groupby(cause[stalled]).sum() if stall_s else pd.Series(dtype=float)
    csv = os.path.splitext(path)[0] + ".csv"
    dist = lp_distance(csv) if os.path.exists(csv) else None
    src = "localiser track (CSV)"
    if dist is None:
        dist = float(np.nansum(np.abs(np.nan_to_num(fwd)) / 1.0 * dt * (drive & moving)) / 1.0)
        src = "LiDAR estimate (rough)"
    longest = max(ev, key=lambda e: e["duration_s"]) if ev else None
    share = stall_s / judged_s if judged_s > 0 else np.nan
    if drive_s < 5: verdict = "NO_DRIVE"
    elif judged_s < 0.5 * drive_s: verdict = "NO_LIDAR (cannot judge)"
    elif share >= FAIL_SHARE or (longest and longest["duration_s"] >= FAIL_LONGEST_S): verdict = "MOTION_FAIL"
    else: verdict = "OK"
    main_cause = by_cause.idxmax() if len(by_cause) else ""
    bv = d["batt"].where(d["batt"] > 0)
    row = {
        "version": f"v{ver}", "type": "mission" if d["leg"].max() > 0 else "manual / teaching",
        "duration_min": round(d["t"].iloc[-1] / 60, 1),
        "batt_max_v": round(bv.max(), 2) if bv.notna().any() else None,
        "batt_min_v": round(bv.min(), 2) if bv.notna().any() else None,
        "drive_cmd_s": round(drive_s, 1), "mean_cmd_driving": round(float(out[drive].mean()), 2) if drive.any() else None,
        "distance_m": round(dist, 1), "distance_source": src, "max_route_leg": int(d["leg"].max()),
        "stalled_s": round(stall_s, 1), "stall_share_%": round(100 * share, 1) if share == share else None,
        "stall_events_2s+": len(ev), "longest_stall_s": longest["duration_s"] if longest else 0,
        **{f"{c}_s": round(float(by_cause.get(c, 0)), 1) for c in REASON},
        "verdict": verdict,
        "failed_at": (f"leg {longest['route_leg']}, t = {longest['t_start_s']} s" if longest and verdict == "MOTION_FAIL" else ""),
        "why_failed": (REASON[main_cause] if verdict == "MOTION_FAIL" and main_cause else ""),
    }
    samples = pd.DataFrame({"dt": dt, "drive": drive, "judged": drive & lidar_ok, "stalled": stalled,
                            "cause": cause, "rest_v": rest, "out": out})
    return row, ev, samples

def fisher_two_sided(a, b, c, d_):
    n1, n2, k, N = a + b, c + d_, a + c, a + b + c + d_
    p = lambda x: math.comb(n1, x) * math.comb(n2, k - x) / math.comb(N, k)
    p0 = p(a)
    return min(1.0, sum(p(x) for x in range(max(0, k - n2), min(k, n1) + 1) if p(x) <= p0 + 1e-12))

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("folder", nargs="?", default=os.path.dirname(os.path.abspath(__file__)))
    ap.add_argument("-o", "--out", default=None)
    ap.add_argument("--rover-map")
    a = ap.parse_args()
    out_path = a.out or os.path.join(a.folder, "battery_motion_report.xlsx")
    rmap = {}
    if a.rover_map:
        m = pd.read_csv(a.rover_map); rmap = dict(zip(m["file"].astype(str), m["rover"].astype(str)))

    def lognum(f):
        m = re.match(r"log_0*(\d+)", os.path.basename(f)); return int(m.group(1)) if m else None
    files = sorted(glob.glob(os.path.join(a.folder, "*.bin")), key=lambda f: (lognum(f) or 0, f))
    files = [f for f in files if os.path.basename(f) != "log_0014.bin"] + \
            [f for f in files if os.path.basename(f) == "log_0014.bin"]
    files.sort(key=lambda f: os.path.getmtime(f) if os.path.basename(f) == "log_0014.bin" else (lognum(f) or 0) * 0 + os.path.getmtime(f))
    files.sort(key=lambda f: (lognum(f) if os.path.basename(f) != "log_0014.bin" else 14.5))

    drives, events, pooled = [], [], []
    for i, f in enumerate(files, 1):
        name = os.path.basename(f)
        rover = rmap.get(name, rover_for(lognum(f)))
        base = {"test_drive": i, "file": name,
                "date": datetime.fromtimestamp(os.path.getmtime(f)).strftime("%Y-%m-%d %H:%M"),
                "rover": rover}
        try:
            row, ev, s = analyse(f, rover)
        except Exception as e:
            drives.append({**base, "verdict": f"ERROR: {e}"}); continue
        drives.append({**base, **row})
        events += [{"test_drive": i, "file": name, "rover": rover, **e} for e in ev]
        pooled.append(s.assign(rover=rover))
        print(f"{i:3d} {name:36s} rover {rover:>5}  max {row['batt_max_v']} V  {row['verdict']:12s} {row['why_failed'][:60]}")

    D = pd.DataFrame(drives); E = pd.DataFrame(events); P = pd.concat(pooled, ignore_index=True)
    D["battery_group"] = np.where(D["batt_max_v"] <= LOW_V, f"LOW (<= {LOW_V} V)", f"NORMAL (> {LOW_V} V)")
    J = D[D["verdict"].isin(["OK", "MOTION_FAIL"])]

    # summary LOW vs NORMAL
    S = (J.groupby("battery_group").agg(test_drives=("file", "count"),
            motion_fail=("verdict", lambda v: int((v == "MOTION_FAIL").sum())),
            drive_time_min=("drive_cmd_s", lambda x: round(x.sum() / 60, 1)),
            stalled_min=("stalled_s", lambda x: round(x.sum() / 60, 1)),
            unexplained_stall_min=("no_motion_cmd_ok_s", lambda x: round(x.sum() / 60, 2)),
            rovers=("rover", lambda r: ", ".join(sorted(set(r)))))
         .reset_index())
    S["fail_rate_%"] = (100 * S["motion_fail"] / S["test_drives"]).round(1)
    S["unexplained_stall_%_of_drive"] = (100 * S["unexplained_stall_min"] / S["drive_time_min"]).round(2)
    notes = []
    if len(S) == 2:
        r = {g: (int(x.motion_fail), int(x.test_drives - x.motion_fail)) for g, x in zip(S.battery_group, S.itertuples())}
        (a1, b1), (c1, d1) = list(r.values())
        p = fisher_two_sided(a1, b1, c1, d1)
        notes.append(f"Fisher exact test, failure rate LOW vs NORMAL: p = {p:.3f} -> " +
                     ("difference unlikely to be chance" if p < 0.05 else "difference could be chance - NOT proven"))
    notes += [
        f"{len(D)} .bin logs found; {len(J)} could be judged (had drive commands and working LiDAR).",
        "No log in this folder comes from rover 8 (newest log is from 5 Dec 2026).",
        "Rover numbers are inferred from file dates and the team timeline - correct them with --rover-map if wrong.",
        "Battery voltage is read by RoverLink only while the rover stands still: values are RESTING voltages, "
        "sag under load is not visible in these logs.",
        "'no_motion_cmd_ok' is the only stall class a weak battery / motor / gearbox can explain; "
        "pivot_blocked = turn on the spot did not rotate the rover.",
        f"Thresholds: drive cmd >= {CMD_MIN}, weak cmd < {CMD_WEAK}, LiDAR scan change < {SCAN_MIN_CM} cm and yaw < {YAW_MIN_DEG} deg "
        f"per 1 s = no motion, >= {STALL_MIN_S} s = stalled; MOTION_FAIL if stalled >= {int(FAIL_SHARE*100)} % of drive "
        f"time or one stall >= {FAIL_LONGEST_S} s; LOW battery = max resting voltage <= {LOW_V} V.",
    ]

    # by resting voltage (0.1 V bins), only judged driving samples
    Q = P[P["judged"]].copy(); Q["v_bin"] = np.floor(Q["rest_v"] * 10) / 10
    V = Q.dropna(subset=["v_bin"]).groupby("v_bin").apply(lambda g: pd.Series({
        "drive_time_min": round(g["dt"].sum() / 60, 1),
        "stalled_%": round(100 * g.loc[g["stalled"], "dt"].sum() / g["dt"].sum(), 1),
        "unexplained_stall_%": round(100 * g.loc[g["cause"] == "no_motion_cmd_ok", "dt"].sum() / g["dt"].sum(), 2),
        "pivot_blocked_%": round(100 * g.loc[g["cause"] == "pivot_blocked", "dt"].sum() / g["dt"].sum(), 2),
        "low_command_%": round(100 * g.loc[g["cause"] == "low_command", "dt"].sum() / g["dt"].sum(), 2),
        "mean_cmd": round(g["out"].mean(), 2),
        "rovers": ", ".join(sorted(set(g["rover"])))})).reset_index().rename(columns={"v_bin": "resting_v_bin"})

    C = (P[P["stalled"]].groupby("cause")["dt"].sum() / 60).round(2).rename("stalled_min").reset_index()
    C["share_%"] = (100 * C["stalled_min"] / C["stalled_min"].sum()).round(1)
    C["meaning"] = C["cause"].map(REASON); C = C.sort_values("stalled_min", ascending=False)

    R = (J.groupby("rover").agg(test_drives=("file", "count"), batt_max_v=("batt_max_v", "max"),
            batt_median_of_max_v=("batt_max_v", "median"),
            motion_fail=("verdict", lambda v: int((v == "MOTION_FAIL").sum())),
            drive_time_min=("drive_cmd_s", lambda x: round(x.sum() / 60, 1)),
            stalled_min=("stalled_s", lambda x: round(x.sum() / 60, 1)),
            pivot_blocked_min=("pivot_blocked_s", lambda x: round(x.sum() / 60, 2)),
            unexplained_min=("no_motion_cmd_ok_s", lambda x: round(x.sum() / 60, 2))).reset_index())
    R["fail_rate_%"] = (100 * R["motion_fail"] / R["test_drives"]).round(1)

    from openpyxl.styles import Font, PatternFill, Alignment
    with pd.ExcelWriter(out_path, engine="openpyxl") as xw:
        S.to_excel(xw, sheet_name="Summary", index=False)
        pd.DataFrame({"Notes": notes}).to_excel(xw, sheet_name="Summary", index=False, startrow=len(S) + 3)
        D.to_excel(xw, sheet_name="Test drives", index=False)
        (E if len(E) else pd.DataFrame({"info": ["no stall events"]})).to_excel(xw, sheet_name="Stall events", index=False)
        V.to_excel(xw, sheet_name="By voltage", index=False)
        C.to_excel(xw, sheet_name="Stall causes", index=False)
        R.to_excel(xw, sheet_name="By rover", index=False)
        red = PatternFill("solid", fgColor="F8D7DA"); grey = PatternFill("solid", fgColor="EEEEEE")
        hdr = PatternFill("solid", fgColor="DDE7F3")
        for ws in xw.book.worksheets:
            for c in ws[1]: c.font = Font(bold=True); c.fill = hdr; c.alignment = Alignment(wrap_text=True, vertical="top")
            for col in ws.columns:
                w = max(len(str(c.value)) if c.value is not None else 0 for c in col[:200])
                ws.column_dimensions[col[0].column_letter].width = min(60, max(9, w + 2))
            ws.freeze_panes = "B2" if ws.title in ("Test drives", "Stall events") else "A2"
        ws = xw.book["Test drives"]
        vcol = [c.column for c in ws[1] if c.value == "verdict"][0]
        for row in ws.iter_rows(min_row=2):
            v = row[vcol - 1].value
            if v == "MOTION_FAIL":
                for c in row: c.fill = red
            elif v and v != "OK":
                for c in row: c.fill = grey
        xw.book["Summary"].column_dimensions["A"].width = 120
    print("\n" + S.to_string(index=False)); print("\n".join(notes)); print("Written:", out_path)

if __name__ == "__main__":
    import warnings; warnings.filterwarnings("ignore")
    main()
