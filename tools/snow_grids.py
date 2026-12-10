#!/usr/bin/env python3
"""Snow mode grids (usage: python3 tools/snow_grids.py cas_box_v3_box_10/LocalPath.h cas_box_log/Snow_log_merged.csv
   cas_box_log/Snow_log_merged_traj.csv cas_box_v3_box_10/LocalPathSnow.h): the LiDAR scans of the snow drive (Snow_log_merged) rasterised into every LocalPath leg frame.
1) parse LocalPath.h (legs, grids, origins in the web-map frame)
2) align the snow SLAM trajectory (lidar_map.py) to the web-map frame (correlative search on the taught walls)
3) per leg: take the snow scans near that leg, refine the pose offset against the leg's taught grid, rasterise
4) snow grid = max(taught grid, snow likelihood)  -> walls that are still there + the snow piles
"""
import re, sys, numpy as np, pandas as pd
from scipy.ndimage import distance_transform_edt
sys.path.insert(0, str(__import__('pathlib').Path(__file__).parent))
import localpath as LP

H = open(sys.argv[1]).read()           # LocalPath.h
CSV, TRAJ, OUT = sys.argv[2], sys.argv[3], sys.argv[4]
grids = {int(k): np.array([int(x) for x in v.split(',')], np.uint8) for k, v in re.findall(r'static const uint8_t kGrid(\d+)\[\] = \{([^}]*)\}', H)}
paths = {int(k): np.array([int(x) for x in v.split(',')], float).reshape(-1, 2) / 100 for k, v in re.findall(r'static const int16_t kPath(\d+)\[\] = \{([^}]*)\}', H)}
legs = []
for m in re.finditer(r'\{(\d+), kPath(\d+), ([\d.]+)f, (-?\d+), (-?\d+), (\d+), (\d+), kGrid\d+, ([-\d.]+)f, ([-\d.]+)f, ([-\d.]+)f, ([-\d.]+)f, ([-\d.]+)f, ([-\d.]+)f\}', H):
    k = int(m.group(2)); nx, ny = int(m.group(6)), int(m.group(7))
    p = grids[k]; g = np.zeros(len(p) * 2, np.uint8); g[0::2] = p & 15; g[1::2] = p >> 4
    g = g[:nx * ny].reshape(nx, ny)
    legs.append(dict(k=k, lo=np.array([int(m.group(4)), int(m.group(5))]) / 100.0, grid=g, path=paths[k],
                     origin=np.array([float(m.group(11)), float(m.group(12)), float(m.group(13))])))
print('legs', len(legs))
SKIP = {6, 7}
NEW_M, SNOW_MAX = 0.6, 12   # snow object = > 0.6 m from any taught wall; at most 12/15 (legs 7-8 in SKIP: IMU curve legs keep their arc)

def T(P, x, y, th):
    c, s = np.cos(th), np.sin(th); return np.c_[x + c * P[:, 0] - s * P[:, 1], y + s * P[:, 0] + c * P[:, 1]]
def inv(P, o):
    c, s = np.cos(-o[2]), np.sin(-o[2]); Q = P - o[:2]; return np.c_[c * Q[:, 0] - s * Q[:, 1], s * Q[:, 0] + c * Q[:, 1]]

# taught walls in the web frame
W = []
for L in legs:
    ij = np.argwhere(L['grid'] >= 13)
    W.append(T(ij * LP.RES + L['lo'] + LP.RES / 2, *L['origin']))
W = np.vstack(W)
lo_w = W.min(0) - 5; n_w = ((W.max(0) + 5 - lo_w) / 0.1).astype(int) + 1
occ = np.ones(n_w, bool); ij = ((W - lo_w) / 0.1).astype(int); occ[ij[:, 0], ij[:, 1]] = False
F = np.exp(-0.5 * (distance_transform_edt(occ) * 0.1 / 0.25) ** 2)
def fscore(P):
    ij = ((P - lo_w) / 0.1).astype(int); ok = (ij[:, 0] >= 0) & (ij[:, 0] < n_w[0]) & (ij[:, 1] >= 0) & (ij[:, 1] < n_w[1])
    return F[ij[ok, 0], ij[ok, 1]].sum() / max(1, len(P))

A = pd.read_csv(CSV); S = A[[c for c in A.columns if c.startswith('lidar_')]].values.astype(float)
Tr = pd.read_csv(TRAJ); pose = np.c_[Tr.x_m, Tr.y_m, np.radians(Tr.theta_deg)]; okp = Tr.matched.values.astype(bool)
idx = [i for i in range(0, len(A), 2) if okp[i]]
scanP = {i: LP.scan_pts(S[i]) for i in range(len(A))}
Ps = np.vstack([T(scanP[i], *pose[i]) for i in idx])
sub = Ps[::7]
best = (fscore(sub), 0, 0, 0)
for step, span, dts in ((1.0, 8, np.radians(np.arange(-20, 21, 5))), (0.25, 4, np.radians(np.arange(-4, 5, 1))), (0.05, 5, np.radians(np.arange(-1, 1.01, 0.25)))):
    b0 = best
    for dth in dts:
        R = T(sub, 0, 0, b0[3] + dth)
        for dx in np.arange(-span, span + 1) * step:
            for dy in np.arange(-span, span + 1) * step:
                sc = fscore(R + [b0[1] + dx, b0[2] + dy])
                if sc > best[0]: best = (sc, b0[1] + dx, b0[2] + dy, b0[3] + dth)
    print('global align stage', step, 'score %.3f dx %.2f dy %.2f dth %.1f' % (best[0], best[1], best[2], np.degrees(best[3])))
_, gx, gy, gth = best
c, s = np.cos(gth), np.sin(gth)
posew = np.c_[gx + c * pose[:, 0] - s * pose[:, 1], gy + s * pose[:, 0] + c * pose[:, 1], pose[:, 2] + gth]
# piecewise: 10 s chunks re-aligned to the taught walls (the SLAM drifts a few m over 166 m), correction chained
CH = 40; corr = np.zeros((len(A), 3)); cur = np.zeros(3); log = []; qual = np.zeros(len(A))
for a in range(0, len(A), CH):
    rng = [i for i in range(a, min(len(A), a + CH)) if okp[i]]
    if len(rng) < 8: corr[a:a + CH] = cur; continue
    cen = posew[rng, :2].mean(0)
    P0 = np.vstack([T(scanP[i], *posew[i]) for i in rng[::2]]) - cen
    def sc_at(cc):
        return fscore(T(P0, 0, 0, cc[2]) + cen + cc[:2])
    b = (sc_at(cur), *cur)
    for step, span, dts in ((0.15, 7, np.radians(np.arange(-6, 7, 1.5))), (0.04, 4, np.radians(np.arange(-1, 1.01, 0.5)))):
        b0 = b
        for dth in dts:
            for dx in np.arange(-span, span + 1) * step:
                for dy in np.arange(-span, span + 1) * step:
                    cc = np.array([b0[1] + dx, b0[2] + dy, b0[3] + dth]); v = sc_at(cc) - 0.02 * np.hypot(dx, dy)
                    if v > b[0]: b = (v, *cc)
    if b[0] > 0.30: cur = np.array(b[1:])
    qual[a:a + CH] = b[0]
    corr[a:a + CH] = cur; log.append((a, round(b[0], 2), *np.round(cur[:2], 2), round(np.degrees(cur[2]), 1)))
    # apply about the chunk centre
    for i in range(a, min(len(A), a + CH)):
        q = T(posew[i:i + 1, :2] - cen, 0, 0, cur[2]) + cen + cur[:2]
        posew[i, :2] = q[0]; posew[i, 2] += cur[2]
    cur_applied = True
print('chunks (rec, score, dx, dy, dth):', log[::3])

out = []
for L in legs:
    g = L['grid']; nx, ny = g.shape; lo = L['lo']
    # snow scans whose pose lies within 2.5 m of this leg's taught path
    pw = T(L['path'], *L['origin'])
    near = [i for i in range(len(A)) if okp[i] and qual[i] >= 0.6 and np.min(np.hypot(*(pw - posew[i, :2]).T)) < 2.5]
    if not near:
        print('leg', L['k'] + 1, 'no snow scans'); out.append((g, g, 0, 0, 0)); continue
    poseL = np.array([np.r_[inv(posew[i:i + 1, :2], L['origin'])[0], posew[i, 2] - L['origin'][2]] for i in near])
    P = [T(scanP[i], *poseL[q]) for q, i in enumerate(near)]
    allP = np.vstack(P)
    def lscore(Q):
        ij = ((Q - lo) / LP.RES).astype(int); ok = (ij[:, 0] >= 0) & (ij[:, 0] < nx) & (ij[:, 1] >= 0) & (ij[:, 1] < ny)
        return g[ij[ok, 0], ij[ok, 1]].sum() / 15.0 / max(1, len(Q))
    sub = allP[::3]; cen = sub.mean(0)
    b = (lscore(sub), 0, 0, 0)
    for step, span, dts in ((0.1, 3, np.radians(np.arange(-3, 4, 1))), (0.03, 3, np.radians(np.arange(-0.6, 0.61, 0.3)))):
        b0 = b
        for dth in dts:
            R = T(sub - cen, 0, 0, b0[3] + dth) + cen
            for dx in np.arange(-span, span + 1) * step:
                for dy in np.arange(-span, span + 1) * step:
                    sc = lscore(R + [b0[1] + dx, b0[2] + dy])
                    if sc > b[0]: b = (sc, b0[1] + dx, b0[2] + dy, b0[3] + dth)
    before = lscore(sub)
    Q = T(allP - cen, 0, 0, b[3]) + cen + [b[1], b[2]]
    occ = np.ones((nx, ny), bool); ij = ((Q - lo) / LP.RES).astype(int)
    k = (ij[:, 0] >= 0) & (ij[:, 0] < nx) & (ij[:, 1] >= 0) & (ij[:, 1] < ny); occ[ij[k, 0], ij[k, 1]] = False
    snow = np.round(15 * np.exp(-0.5 * (distance_transform_edt(occ) * LP.RES / LP.SIG) ** 2)).astype(np.uint8)
    # 10.12. (log_101: leg 2 locked on shifted copies of walls, best taught pose 0.5-1 m / 3-6 deg away): add ONLY new
    # objects - snow cells more than NEW_M from every taught wall cell, capped at SNOW_MAX - never a shifted copy of a wall
    tw = distance_transform_edt(g < 10) * LP.RES                  # m to the nearest taught wall cell
    snew = np.where((tw > NEW_M) & (snow >= 1), np.minimum(snow, SNOW_MAX), 0).astype(np.uint8)
    merged = np.maximum(g, snew)
    # localisation check: mean per-scan score at the refined poses, taught grid vs snow grid
    def per(gr):
        v = []
        for q, i in enumerate(near):
            Pi = T(P[q] - cen, 0, 0, b[3]) + cen + [b[1], b[2]]
            ij = ((Pi - lo) / LP.RES).astype(int); ok = (ij[:, 0] >= 0) & (ij[:, 0] < nx) & (ij[:, 1] >= 0) & (ij[:, 1] < ny)
            if len(Pi): v.append(gr[ij[ok, 0], ij[ok, 1]].sum() / 15.0 / len(Pi))
        return np.mean(v)
    print('leg %d: %d snow scans, fit %.2f -> %.2f (dx %.2f dy %.2f dth %.1f), scan score taught %.2f -> snow %.2f, new wall cells %d'
          % (L['k'] + 1, len(near), before, b[0], b[1], b[2], np.degrees(b[3]), per(g), per(merged), int(((snow >= 13) & (g < 6)).sum())))
    # snow PATH in the leg frame: the longest run of consecutive near records, projected on the taught path
    tp = L['path']; tcum = np.r_[0, np.cumsum(np.hypot(*np.diff(tp, axis=0).T))]
    runs, cur_r = [], [near[0]]
    for i in near[1:]:
        if i - cur_r[-1] <= 12: cur_r.append(i)
        else: runs.append(cur_r); cur_r = [i]
    runs.append(cur_r); run = max(runs, key=len)
    PL = np.array([T(poseL[near.index(i):near.index(i) + 1, :2] - cen, 0, 0, b[3])[0] + cen + [b[1], b[2]] for i in run])
    sproj = np.array([tcum[np.argmin(np.hypot(*(tp - p).T))] for p in PL])
    keep = (sproj >= -0.3) & (sproj <= tcum[-1] + 0.3)
    PL = PL[keep]
    spath = None
    if len(PL) >= 6:
        PL = np.c_[pd.Series(PL[:, 0]).rolling(5, center=True, min_periods=1).mean(), pd.Series(PL[:, 1]).rolling(5, center=True, min_periods=1).mean()]
        # keep only forward progress along the taught path (no back-and-forth of manual turns)
        sp2 = np.array([tcum[np.argmin(np.hypot(*(tp - p).T))] for p in PL]); mono = np.maximum.accumulate(sp2)
        PL = PL[np.r_[True, np.diff(mono) > 0.02]]
        d = np.r_[0, np.cumsum(np.hypot(*np.diff(PL, axis=0).T))]
        # start where the snow drive passes the leg origin (within 1.0 m), end at the taught path end
        dist0 = np.hypot(*PL.T); i0 = int(np.argmax(dist0 < 1.0)) if (dist0 < 1.0).any() else -1
        sp3 = np.array([tcum[np.argmin(np.hypot(*(tp - p).T))] for p in PL])
        i1 = int(np.argmax(sp3 >= tcum[-1] - 0.1)) if (sp3 >= tcum[-1] - 0.1).any() else len(PL) - 1
        if i0 < 0 or i1 - i0 < 4: d = np.array([0.0]); print('   snow path leg %d: does not pass the leg origin - taught path kept' % (L['k'] + 1))
        else:
            PL = PL[i0:i1 + 1]; d = np.r_[0, np.cumsum(np.hypot(*np.diff(PL, axis=0).T))]
        if d[-1] > 0.5 * tcum[-1]:
            sp = np.arange(0, d[-1] + 1e-9, 0.25)
            spath = np.c_[np.interp(sp, d, PL[:, 0]), np.interp(sp, d, PL[:, 1])]
            off = np.hypot(*(spath[:, None, :] - tp[None, :, :]).transpose(2, 0, 1)).min(1)
            print('   snow path leg %d: %.1f m (taught %.1f m), start %.2f m from the leg origin, off the taught path mean %.2f max %.2f m'
                  % (L['k'] + 1, sp[-1], tcum[-1], np.hypot(*spath[0]), off.mean(), off.max()))
    L['spath'] = spath
    out.append((g, merged, len(near), per(g), per(merged)))

with open(OUT, 'w') as f:
    f.write('#pragma once\n// LocalPathSnow - SNOW MODE wall maps (10.12.2026): the same legs, frames and paths as LocalPath.h, but every grid =\n')
    f.write('// max(taught grid, likelihood of the snow drive scans) - walls still there + the snow piles. Made by\n')
    f.write('// snow_grids.py from Snow_log_merged (Snow_log_1 + Snow_log_2, manual drive of the whole route, 10.12.).\n')
    f.write('// Per leg: snow scans used, mean scan score taught grid -> snow grid:\n')
    for L, o in zip(legs, out):
        f.write(f'//   leg {L["k"] + 1}: {o[2]} scans, {o[3]:.2f} -> {o[4]:.2f}\n')
    f.write('#include <stdint.h>\nnamespace LocalPathSnow {\n')
    for L, o in zip(legs, out):
        gg = o[1].ravel()
        if len(gg) % 2: gg = np.r_[gg, 0]
        packed = (gg[0::2] & 15) | ((gg[1::2] & 15) << 4)
        f.write(f'static const uint8_t kGrid{L["k"]}[] = {{{",".join(map(str, packed))}}};\n')
    f.write('static const uint8_t* const kGrid[] = {' + ', '.join(f'kGrid{L["k"]}' for L in legs) + '};\n')
    f.write('// SNOW PATH per leg (leg frame, cm, every 25 cm) - the snow drive, nullptr = keep the taught path\n')
    for L in legs:
        if L['spath'] is not None:
            pc = np.round(L['spath'] * 100).astype(int).ravel()
            f.write(f'static const int16_t kPath{L["k"]}[] = {{{",".join(map(str, pc))}}};\n')
    f.write('static const int16_t* const kPath[] = {' + ', '.join((f'kPath{L["k"]}' if L['spath'] is not None and L['k'] not in SKIP else 'nullptr') for L in legs) + '};\n')
    f.write('static const uint16_t kPathN[] = {' + ', '.join(str(len(L['spath']) if L['spath'] is not None and L['k'] not in SKIP else 0) for L in legs) + '};\n')
    f.write('static const float kPathS[] = {' + ', '.join((f'{(len(L["spath"]) - 1) * 0.25:.3f}f' if L['spath'] is not None and L['k'] not in SKIP else '0.0f') for L in legs) + '};\n')
    f.write('}  // namespace LocalPathSnow\n')
print('written', OUT)
