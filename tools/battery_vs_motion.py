#!/usr/bin/env python3
"""
battery_vs_motion.py - does the rover battery voltage explain "rover won't move" failures?

Input : a folder of CAS Box log CSVs (the format written by analyze_log.py).
Output: one Excel file with these sheets
  Summary        LOW (max battery <= --low-v) vs NORMAL logs: failure rate + significance test
  By voltage     all drive segments pooled into 0.1 V bins: speed, speed per command, stall share
  Stall causes   stalled time split by the most likely reason (see below)
  Drive segments one row per continuous drive command: voltage, distance, speed, yaw, cause
  Per log        one row per log
  By rover       per rover number
  Settings       thresholds used, so anyone can rerun it identically

How motion is measured (per 0.25 s sample):
  * path progress = step of the localiser track (lp_x, lp_y), only while located = 1;
    steps > --jump-m are localiser re-anchors, not driving, and are dropped
  * IMU          = yaw change; |yaw rate| > --yaw-rate-min means the rover is turning
  * "moving"     = path speed > --speed-min  OR  yaw rate > --yaw-rate-min
  * LiDAR change is used as a fallback when the rover is not located

Voltage: RoverLink polls the battery only while the rover stands still, so battery_v during a
drive is the last RESTING voltage before it. Each drive segment is labelled with that value.
Sag under load cannot be seen in these logs.

Stall cause per stalled sample (first rule that matches):
  safety_stop      safety != 0 (obstacle / fall logic stopped it - not the battery)
  link_problem     rover_rtt_ms == 0 or > --rtt-max (commands probably not arriving)
  low_command      mean |out| < --cmd-weak (command too weak to break away on the ground)
  no_motion_cmd_ok command strong, link fine, no safety, still not moving
                   -> the only class a weak battery / motor / gearbox can explain

Usage:
  python3 battery_vs_motion.py "<log folder>" -o battery_vs_motion.xlsx
  python3 battery_vs_motion.py "<log folder>" --rover-map rovers.csv   # columns file,rover
"""
import argparse, glob, os, re, sys
import numpy as np
import pandas as pd


def get_args():
    p = argparse.ArgumentParser()
    p.add_argument("folder")
    p.add_argument("-o", "--out", default="battery_vs_motion.xlsx")
    p.add_argument("--pattern", default="**/*.csv")
    p.add_argument("--rover-map", help="CSV with columns file,rover")
    p.add_argument("--low-v", type=float, default=11.9, help="log max battery <= this = LOW")
    p.add_argument("--cmd-min", type=float, default=0.10, help="|out| that counts as driving")
    p.add_argument("--cmd-weak", type=float, default=0.20, help="|out| below = weak command")
    p.add_argument("--speed-min", type=float, default=0.03, help="m/s path speed = moving")
    p.add_argument("--yaw-rate-min", type=float, default=3.0, help="deg/s = turning")
    p.add_argument("--lidar-min", type=float, default=4.0, help="cm/window LiDAR change = moving")
    p.add_argument("--win-s", type=float, default=1.0, help="smoothing window for motion")
    p.add_argument("--jump-m", type=float, default=0.5, help="track step > this = re-anchor")
    p.add_argument("--rtt-max", type=float, default=300, help="ms round trip = link problem")
    p.add_argument("--min-seg-s", type=float, default=1.0, help="ignore shorter drive segments")
    p.add_argument("--stall-s", type=float, default=1.0,
                   help="no motion this long under command = stalled (allows for ramp-up)")
    p.add_argument("--fail-frac", type=float, default=0.3,
                   help="log is MOTION_FAIL if stalled share of drive time >= this")
    return p.parse_args()


def rover_from_path(path):
    m = re.search(r"(?:rover|cas[-_ ]?box|box|r)[-_ ]?0*(\d{1,2})(?!\d)", path, re.I)
    return int(m.group(1)) if m else None


def wrap(a):
    return (a + 180.0) % 360.0 - 180.0


def per_sample(d, a):
    """Adds motion / stall / cause columns to one log."""
    t = d["t_s"].to_numpy(float)
    dt = np.diff(t, prepend=t[0])
    dt[dt <= 0] = np.nan
    med_dt = float(np.nanmedian(dt)) if np.isfinite(dt).any() else 0.25
    w = max(1, int(round(a.win_s / med_dt)))

    out = (d["out_l"].abs() + d["out_r"].abs()) / 2
    drive = (d["out_l"].abs() >= a.cmd_min) | (d["out_r"].abs() >= a.cmd_min)

    # path progress from the localiser track
    located = d["located"].astype(bool) if "located" in d else pd.Series(True, index=d.index)
    step = np.hypot(d["lp_x"].diff(), d["lp_y"].diff()) if {"lp_x", "lp_y"} <= set(d) \
        else pd.Series(np.nan, index=d.index)
    valid = located & located.shift(1, fill_value=False) & (step <= a.jump_m)
    step_ok = step.where(valid, np.nan)
    speed = (step_ok.rolling(w, min_periods=1).sum()
             / pd.Series(dt, index=d.index).rolling(w, min_periods=1).sum())

    # IMU yaw rate
    yaw = d["yaw_iso_deg"].to_numpy(float)
    dyaw = np.abs(wrap(np.diff(yaw, prepend=yaw[0])))
    yaw_rate = (pd.Series(dyaw, index=d.index).rolling(w, min_periods=1).sum()
                / pd.Series(dt, index=d.index).rolling(w, min_periods=1).sum())

    # LiDAR fallback when not located
    lid_cols = [c for c in d.columns if c.startswith("lidar_")]
    lid_change = pd.Series(np.nan, index=d.index)
    if lid_cols:
        L = d[lid_cols].to_numpy(float)
        L[L <= 0] = np.nan
        diff = np.full(len(d), np.nan)
        if len(d) > w:
            with np.errstate(all="ignore"):
                diff[w:] = np.nanmedian(np.abs(L[w:] - L[:-w]), axis=1)
        lid_change = pd.Series(diff, index=d.index)

    moving_path = speed > a.speed_min
    moving_imu = yaw_rate > a.yaw_rate_min
    moving_lidar = (~valid) & (lid_change > a.lidar_min)
    moving = moving_path | moving_imu | moving_lidar

    # stalled = commanded and not moving for at least stall_s (so ramp-up is not counted)
    k = max(1, int(round(a.stall_s / med_dt)))
    not_moving_cmd = (drive & ~moving).astype(int)
    stalled = not_moving_cmd.rolling(k, min_periods=k).min().fillna(0).astype(bool)

    safety = d["safety"].fillna(0) != 0 if "safety" in d else pd.Series(False, index=d.index)
    rtt = d["rover_rtt_ms"].fillna(0) if "rover_rtt_ms" in d else pd.Series(50, index=d.index)
    link_bad = (rtt <= 0) | (rtt > a.rtt_max)
    cause = np.select(
        [~stalled, safety, link_bad, out < a.cmd_weak],
        ["", "safety_stop", "link_problem", "low_command"],
        default="no_motion_cmd_ok")

    # resting voltage = last battery value (RoverLink polls only at standstill), 0 = unknown
    batt = d["battery_v"].where(d["battery_v"] > 0).ffill()

    return pd.DataFrame({
        "t": t, "dt": np.nan_to_num(dt, nan=med_dt), "drive": drive, "out": out,
        "step": step_ok.fillna(0), "path_ok": valid, "speed": speed, "yaw_rate": yaw_rate,
        "moving": moving, "stalled": stalled, "cause": cause, "batt": batt,
        "leg": d["route_leg"] if "route_leg" in d else np.nan,
    })


def segments(s, a, file, rover):
    """One row per continuous drive command."""
    seg_id = (s["drive"] != s["drive"].shift()).cumsum()
    rows = []
    for _, g in s[s["drive"]].groupby(seg_id[s["drive"]]):
        dur = g["dt"].sum()
        if dur < a.min_seg_s:
            continue
        dist = g["step"].sum()
        tracked = g.loc[g["path_ok"], "dt"].sum()
        stall_s = g.loc[g["stalled"], "dt"].sum()
        causes = g.loc[g["stalled"], "cause"].value_counts()
        rows.append({
            "file": file, "rover": rover,
            "t_start_s": round(g["t"].iloc[0], 1), "duration_s": round(dur, 1),
            "route_leg": g["leg"].iloc[0],
            "resting_batt_v": round(g["batt"].iloc[0], 2) if pd.notna(g["batt"].iloc[0]) else None,
            "mean_cmd": round(g["out"].mean(), 3),
            "distance_m": round(dist, 2),
            "tracked_share": round(tracked / dur, 2),
            "speed_mps": round(dist / tracked, 3) if tracked > 0 else None,
            "speed_per_cmd": round(dist / tracked / g["out"].mean(), 3)
                if tracked > 0 and g["out"].mean() > 0 else None,
            "yaw_change_deg": round(g["yaw_rate"].mul(g["dt"]).sum(), 1),
            "stalled_s": round(stall_s, 1), "stall_share": round(stall_s / dur, 3),
            "main_stall_cause": causes.index[0] if len(causes) else "",
        })
    return rows


def analyse(path, a, rover):
    d = pd.read_csv(path, low_memory=False)
    need = {"t_s", "battery_v", "out_l", "out_r", "yaw_iso_deg"}
    if not need <= set(d.columns):
        return {"status": "SKIPPED (columns missing)"}, [], None
    s = per_sample(d, a)
    segs = segments(s, a, os.path.basename(path), rover)
    drv = s[s["drive"]]
    drive_s = drv["dt"].sum()
    stall_s = drv.loc[drv["stalled"], "dt"].sum()
    frac = stall_s / drive_s if drive_s > 0 else np.nan
    verdict = "NO_DRIVE" if drive_s < 2 else ("MOTION_FAIL" if frac >= a.fail_frac else "OK")
    b = d["battery_v"].where(d["battery_v"] > 0)
    cause_s = drv[drv["stalled"]].groupby("cause")["dt"].sum()
    summary = {
        "status": "ok", "duration_s": round(s["t"].iloc[-1] - s["t"].iloc[0], 1),
        "batt_max_v": round(b.max(), 2), "batt_median_v": round(b.median(), 2),
        "batt_min_v": round(b.min(), 2),
        "drive_cmd_s": round(drive_s, 1), "distance_m": round(s["step"].sum(), 1),
        "max_route_leg": int(d["route_leg"].max()) if "route_leg" in d else None,
        "stalled_s": round(stall_s, 1), "stall_share": round(frac, 3) if frac == frac else None,
        **{f"stall_{c}_s": round(cause_s.get(c, 0), 1) for c in
           ["safety_stop", "link_problem", "low_command", "no_motion_cmd_ok"]},
        "verdict": verdict,
    }
    s = s.assign(file=os.path.basename(path), rover=rover)
    return summary, segs, s


def main():
    a = get_args()
    files = sorted(glob.glob(os.path.join(a.folder, a.pattern), recursive=True))
    if not files:
        sys.exit(f"No CSV files in {a.folder!r} matching {a.pattern!r}")
    rmap = {}
    if a.rover_map:
        m = pd.read_csv(a.rover_map)
        rmap = {os.path.basename(str(f)): r for f, r in zip(m["file"], m["rover"])}

    logs, segs, samples = [], [], []
    for f in files:
        rover = rmap.get(os.path.basename(f), rover_from_path(f))
        try:
            summ, sg, s = analyse(f, a, rover)
        except Exception as e:
            summ, sg, s = {"status": f"ERROR: {e}"}, [], None
        logs.append({"file": os.path.relpath(f, a.folder), "rover": rover, **summ})
        segs += sg
        if s is not None:
            samples.append(s[s["drive"]])
        print(f"{logs[-1]['file']:45s} max {summ.get('batt_max_v', '-'):>6} V  "
              f"{summ.get('distance_m', '-'):>7} m  {summ.get('verdict', summ['status'])}")

    logs = pd.DataFrame(logs)
    segs = pd.DataFrame(segs)
    samp = pd.concat(samples, ignore_index=True) if samples else pd.DataFrame()

    # --- LOW vs NORMAL logs -------------------------------------------------------------
    ok = logs[logs["status"] == "ok"].copy()
    ok["battery_group"] = np.where(ok["batt_max_v"] <= a.low_v, f"LOW (<= {a.low_v} V)",
                                   f"NORMAL (> {a.low_v} V)")
    logs = logs.merge(ok[["file", "battery_group"]], on="file", how="left")
    judged = ok[ok["verdict"] != "NO_DRIVE"]
    summary = (judged.groupby("battery_group")
               .agg(logs=("file", "count"),
                    motion_fail_logs=("verdict", lambda v: int((v == "MOTION_FAIL").sum())),
                    drive_time_s=("drive_cmd_s", "sum"), distance_m=("distance_m", "sum"),
                    stalled_s=("stalled_s", "sum"),
                    stall_no_motion_cmd_ok_s=("stall_no_motion_cmd_ok_s", "sum"))
               .reset_index())
    summary["fail_rate_%"] = (100 * summary["motion_fail_logs"] / summary["logs"]).round(1)
    summary["stall_share_%"] = (100 * summary["stalled_s"] / summary["drive_time_s"]).round(1)
    summary["unexplained_stall_%"] = (100 * summary["stall_no_motion_cmd_ok_s"]
                                      / summary["drive_time_s"]).round(1)

    notes = [f"{len(files)} files, {len(ok)} analysed, {len(judged)} with drive commands"]
    try:
        from scipy.stats import fisher_exact, spearmanr
        if len(summary) == 2:
            tab = [[int(r.motion_fail_logs), int(r.logs - r.motion_fail_logs)]
                   for r in summary.itertuples()]
            _, p = fisher_exact(tab)
            notes.append(f"Fisher exact test, MOTION_FAIL rate LOW vs NORMAL logs: p = {p:.4f} "
                         + ("-> difference unlikely to be chance" if p < 0.05
                            else "-> difference could be chance, NOT proven"))
        else:
            notes.append("Only one battery group present - no LOW vs NORMAL comparison possible")
        sg = segs.dropna(subset=["resting_batt_v", "speed_per_cmd"]) if len(segs) else segs
        if len(sg) >= 10 and sg["resting_batt_v"].nunique() > 2:
            r, p = spearmanr(sg["resting_batt_v"], sg["speed_per_cmd"])
            notes.append(f"Spearman, resting voltage vs speed-per-command over {len(sg)} "
                         f"segments: rho = {r:.2f}, p = {p:.4f} "
                         "(rho > 0 and p < 0.05 = lower voltage really gives slower driving)")
    except ImportError:
        notes.append("scipy not installed - no significance tests")

    # --- pooled by voltage bin ----------------------------------------------------------
    if len(samp):
        samp["v_bin"] = (np.floor(samp["batt"] * 10) / 10).round(1)
        g = samp.dropna(subset=["v_bin"]).groupby("v_bin")
        by_v = pd.DataFrame({
            "drive_time_s": g["dt"].sum().round(1),
            "distance_m": g["step"].sum().round(1),
            "mean_cmd": g["out"].mean().round(3),
            "stalled_s": g.apply(lambda x: x.loc[x["stalled"], "dt"].sum()).round(1),
            "unexplained_stall_s": g.apply(
                lambda x: x.loc[x["cause"] == "no_motion_cmd_ok", "dt"].sum()).round(1),
            "logs": g["file"].nunique(), "rovers": g["rover"].nunique(),
        }).reset_index().rename(columns={"v_bin": "resting_batt_v_bin"})
        tracked = g.apply(lambda x: x.loc[x["path_ok"], "dt"].sum())
        by_v["speed_mps"] = (by_v["distance_m"] / tracked.values).round(3)
        by_v["speed_per_cmd"] = (by_v["speed_mps"] / by_v["mean_cmd"]).round(3)
        by_v["stall_share_%"] = (100 * by_v["stalled_s"] / by_v["drive_time_s"]).round(1)
        by_v["unexplained_stall_%"] = (100 * by_v["unexplained_stall_s"]
                                       / by_v["drive_time_s"]).round(1)
        st = samp[samp["stalled"]]
        causes = (st.groupby(["cause"])["dt"].sum().round(1).rename("stalled_s")
                  .reset_index().sort_values("stalled_s", ascending=False))
        causes["share_%"] = (100 * causes["stalled_s"] / causes["stalled_s"].sum()).round(1)
    else:
        by_v = causes = pd.DataFrame()

    by_rover = (judged.groupby("rover", dropna=False)
                .agg(logs=("file", "count"), batt_max_v=("batt_max_v", "max"),
                     distance_m=("distance_m", "sum"), drive_s=("drive_cmd_s", "sum"),
                     stalled_s=("stalled_s", "sum"),
                     motion_fail_logs=("verdict", lambda v: int((v == "MOTION_FAIL").sum())))
                .reset_index())

    settings = pd.DataFrame({"setting": list(vars(a)), "value": [str(v) for v in vars(a).values()]})
    with pd.ExcelWriter(a.out, engine="openpyxl") as xw:
        summary.to_excel(xw, sheet_name="Summary", index=False)
        pd.DataFrame({"notes": notes}).to_excel(xw, sheet_name="Summary", index=False,
                                                startrow=len(summary) + 3)
        by_v.to_excel(xw, sheet_name="By voltage", index=False)
        causes.to_excel(xw, sheet_name="Stall causes", index=False)
        segs.to_excel(xw, sheet_name="Drive segments", index=False)
        logs.to_excel(xw, sheet_name="Per log", index=False)
        by_rover.to_excel(xw, sheet_name="By rover", index=False)
        settings.to_excel(xw, sheet_name="Settings", index=False)
        for ws in xw.book.worksheets:
            for col in ws.columns:
                ws.column_dimensions[col[0].column_letter].width = \
                    min(70, max(10, max(len(str(c.value or "")) for c in col) + 2))
            ws.freeze_panes = "A2"

    print("\n" + summary.to_string(index=False))
    if len(by_v):
        print("\n" + by_v.to_string(index=False))
        print("\n" + causes.to_string(index=False))
    print("\n" + "\n".join(notes) + f"\nWritten: {a.out}")


if __name__ == "__main__":
    import warnings
    warnings.filterwarnings("ignore")
    main()