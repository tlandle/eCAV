#!/usr/bin/env python3
"""Interactions around locale crossings on recorded trajectories (pNEUMA).

For one trace (the parsed 5 Hz cache the replay writes) and one network, this
measures, per locale side and tiling shift:
  crossings per vehicle-km and per track-second;
  the share of crossings followed within H seconds by
    (a) a close interaction of the crossing road user: constant-velocity
        closest approach to another tracked road user within D metres
        (centre distance) reached within TTC seconds,
    (b) a motion change of the crossing road user: longitudinal acceleration
        of at least A m/s^2 in magnitude, or a heading change of at least
        20 degrees while moving faster than 2 m/s;
  the same shares for an arbitrary instant on the network (the base rate);
  the time from a crossing to its first close interaction;
  the share of interacting pairs whose two road users are in different
  locales at that cycle (interaction context that spans a boundary).
The indicators are surrogate measures on recorded motion. They are not
collisions and say nothing about whether a forecast would have changed the
outcome.

Usage: crossing_interactions.py --cache TRACES.pkl --net NET --out OUT.json
       [--tiles 100,200,300,400,500,600] [--shifts 0,100,200] [--D 2.0]
"""
import argparse, json, os, pickle, sys, time
import numpy as np
from scipy.spatial import cKDTree
import sumolib
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import pneuma_survey as ps

CYCLE = 0.2
HORIZONS = (0.5, 1.0, 2.0, 3.0, 5.0)
TTCS = (1.0, 1.5, 2.0, 3.0)
ACCS = (2.0, 3.0)

def tile_shifted(anchors, tile_m, shift):
    ids = sorted(anchors)
    x0 = min(anchors[i][0] for i in ids) - shift; y0 = min(anchors[i][1] for i in ids) - shift
    tiles = {}
    for i in ids:
        tiles.setdefault((int((anchors[i][0] - x0) // tile_m), int((anchors[i][1] - y0) // tile_m)), len(tiles))
    return {i: tiles[(int((anchors[i][0] - x0) // tile_m), int((anchors[i][1] - y0) // tile_m))] for i in ids}

def fwd_min(a, n, starts, ends):
    """Forward rolling minimum over n samples, not crossing track ends."""
    out = np.empty_like(a)
    for s, e in zip(starts, ends):
        seg = a[s:e]
        if len(seg) == 0: continue
        pad = np.concatenate([seg, np.full(n - 1, np.inf, dtype=seg.dtype)])
        out[s:e] = np.lib.stride_tricks.sliding_window_view(pad, n).min(axis=1)
    return out

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--cache", required=True); ap.add_argument("--net", required=True); ap.add_argument("--out", required=True)
    ap.add_argument("--tiles", default="100,200,300,400,500,600"); ap.add_argument("--shifts", default="0,100,200")
    ap.add_argument("--D", type=float, default=2.0); ap.add_argument("--R", type=float, default=100.0)
    a = ap.parse_args(); t0 = time.time()
    traces = pickle.load(open(a.cache, "rb"))
    net = sumolib.net.readNet(a.net, withInternal=False); P = ps.partition(net)
    kmin = min(int(t[1][0]) for t in traces)
    # flat sample arrays
    starts, ends, K, X, Y, VX, VY, ON, IDX = [], [], [], [], [], [], [], [], []
    n = 0
    for tid, k5, x5, y5, on, i5 in traces:
        if len(k5) < 2: continue
        starts.append(n); n += len(k5); ends.append(n)
        K.append(k5 - kmin); X.append(x5); Y.append(y5); ON.append(on); IDX.append(i5)
        VX.append(np.gradient(x5, k5 * CYCLE)); VY.append(np.gradient(y5, k5 * CYCLE))
    K = np.concatenate(K); X = np.concatenate(X); Y = np.concatenate(Y); VX = np.concatenate(VX); VY = np.concatenate(VY)
    ON = np.concatenate(ON); IDX = np.concatenate(IDX); starts = np.array(starts); ends = np.array(ends)
    SPD = np.hypot(VX, VY)
    # longitudinal acceleration and heading change per sample (within a track)
    ACC = np.zeros(n); HEAD = np.arctan2(VY, VX)
    # speed smoothed over 1 s (five samples) before differentiating: positions are
    # tracked from drone video and a raw 5 Hz second difference is dominated by noise
    for s, e in zip(starts, ends):
        sp = SPD[s:e]
        if e - s >= 5: sp = np.convolve(np.pad(sp, 2, mode="edge"), np.ones(5) / 5.0, mode="valid")
        ACC[s:e] = np.gradient(sp, K[s:e] * CYCLE)
    # pairwise constant-velocity closest approach per cycle
    order = np.argsort(K, kind="stable"); Ks = K[order]; cuts = np.flatnonzero(np.diff(Ks)) + 1
    groups = np.split(order, cuts)
    minttc = np.full(n, np.inf, dtype=np.float32)
    PI, PJ, PT = [], [], []
    for g in groups:
        g = g[ON[g]]
        if len(g) < 2: continue
        pts = np.c_[X[g], Y[g]]
        pr = cKDTree(pts).query_pairs(a.R, output_type="ndarray")
        if len(pr) == 0: continue
        i, j = g[pr[:, 0]], g[pr[:, 1]]
        dx, dy = X[j] - X[i], Y[j] - Y[i]; dvx, dvy = VX[j] - VX[i], VY[j] - VY[i]
        qa = dvx * dvx + dvy * dvy; qb = 2.0 * (dx * dvx + dy * dvy); qc = dx * dx + dy * dy - a.D * a.D
        disc = qb * qb - 4.0 * qa * qc
        ttc = np.full(len(i), np.inf)
        m = (qb < 0) & (disc >= 0) & (qa > 1e-6)
        ttc[m] = (-qb[m] - np.sqrt(disc[m])) / (2.0 * qa[m])
        ttc[qc <= 0] = 0.0
        keep = ttc <= max(HORIZONS)
        if keep.any():
            i, j, ttc = i[keep], j[keep], ttc[keep].astype(np.float32)
            np.minimum.at(minttc, i, ttc); np.minimum.at(minttc, j, ttc)
            PI.append(i); PJ.append(j); PT.append(ttc)
    PI = np.concatenate(PI); PJ = np.concatenate(PJ); PT = np.concatenate(PT)
    print(f"samples {n}, tracks {len(starts)}, interacting pair-cycles (TTC <= {max(HORIZONS)} s) {len(PT)} ({time.time()-t0:.0f}s)", flush=True)
    # forward windows: any close interaction / motion change within H after each sample
    FW = {}
    for H in HORIZONS:
        nH = max(1, int(round(H / CYCLE)))
        FW[("ttc", H)] = fwd_min(minttc, nH, starts, ends)
        FW[("acc", H)] = -fwd_min(-np.abs(ACC).astype(np.float32), nH, starts, ends)
        # heading change over the window while moving
        hc = np.zeros(n, dtype=np.float32)
        for s, e in zip(starts, ends):
            if e - s <= nH: continue
            d = np.abs(np.angle(np.exp(1j * (HEAD[s + nH:e] - HEAD[s:e - nH]))))
            mv = (SPD[s:e - nH] > 2.0) & (SPD[s + nH:e] > 2.0)
            hc[s:e - nH] = np.where(mv, np.degrees(d), 0.0)
        FW[("turn", H)] = hc
    # first-interaction delay after each sample, for the delay distribution at crossings (TTC <= 1.5 s)
    nmax = int(round(max(HORIZONS) / CYCLE))
    rows = []; dist_km = float((SPD[ON] * CYCLE).sum() / 1000.0); track_s = float(ON.sum() * CYCLE)
    for tile in [int(v) for v in a.tiles.split(",")]:
        for shift in [int(v) for v in a.shifts.split(",")]:
            if shift >= tile: continue
            grp = tile_shifted(P["anchors"], tile, shift)
            lab_of_pt = np.array([grp.get(l, -1) for l in P["LAB"]])
            LAB = np.where(ON, lab_of_pt[IDX], -1)
            L = len(set(grp.values()))
            # crossings: first sample in a new locale, against the last valid label of the track
            cross = []
            for s, e in zip(starts, ends):
                lab = LAB[s:e]; v = np.flatnonzero(lab >= 0)
                if len(v) < 2: continue
                ch = v[1:][lab[v[1:]] != lab[v[:-1]]]
                cross.append(s + ch)
            cross = np.concatenate(cross) if cross else np.zeros(0, dtype=int)
            valid = np.flatnonzero(LAB >= 0)
            base = {"tile_m": tile, "shift_m": shift, "L": L, "crossings": int(len(cross)), "vehicle_km": dist_km, "track_s": track_s,
                    "crossings_per_vehicle_km": len(cross) / dist_km if dist_km else None, "crossings_per_track_s": len(cross) / track_s if track_s else None}
            # interacting pairs that span a boundary
            li, lj = LAB[PI], LAB[PJ]; both = (li >= 0) & (lj >= 0)
            for th in TTCS:
                sel = both & (PT <= th)
                base[f"pairs_ttc{th}"] = int(sel.sum()); base[f"pairs_cross_locale_frac_ttc{th}"] = float((li[sel] != lj[sel]).mean()) if sel.any() else None
            for H in HORIZONS:
                r = dict(base); r["horizon_s"] = H
                for th in TTCS:
                    r[f"cross_conflict_frac_ttc{th}"] = float((FW[("ttc", H)][cross] <= th).mean()) if len(cross) else None
                    r[f"base_conflict_frac_ttc{th}"] = float((FW[("ttc", H)][valid] <= th).mean())
                for ac in ACCS:
                    r[f"cross_accel_frac_{ac}"] = float((FW[("acc", H)][cross] >= ac).mean()) if len(cross) else None
                    r[f"base_accel_frac_{ac}"] = float((FW[("acc", H)][valid] >= ac).mean())
                r["cross_turn_frac_20deg"] = float((FW[("turn", H)][cross] >= 20.0).mean()) if len(cross) else None
                r["base_turn_frac_20deg"] = float((FW[("turn", H)][valid] >= 20.0).mean())
                r["cross_any_frac"] = float(((FW[("ttc", H)][cross] <= 1.5) | (FW[("acc", H)][cross] >= 2.0) | (FW[("turn", H)][cross] >= 20.0)).mean()) if len(cross) else None
                r["base_any_frac"] = float(((FW[("ttc", H)][valid] <= 1.5) | (FW[("acc", H)][valid] >= 2.0) | (FW[("turn", H)][valid] >= 20.0)).mean())
                rows.append(r)
            # delay from a crossing to the first cycle with TTC <= 1.5 s (within 5 s)
            if len(cross):
                end_of = np.zeros(n, dtype=np.int64)
                for s, e in zip(starts, ends): end_of[s:e] = e
                delays = []
                for g in cross:
                    w = minttc[g:min(g + nmax, end_of[g])]; h = np.flatnonzero(w <= 1.5)
                    if len(h): delays.append(h[0] * CYCLE)
                d = np.array(delays)
                rows[-1]["delay_to_first_ttc1.5_s"] = {"n": int(len(d)), "p10": float(np.percentile(d, 10)) if len(d) else None, "p50": float(np.median(d)) if len(d) else None, "p90": float(np.percentile(d, 90)) if len(d) else None,
                                                       "frac_within_1s": float((d <= 1.0).mean()) if len(d) else None}
            print(f"tile {tile} shift {shift}: L {L} crossings {len(cross)} per veh-km {base['crossings_per_vehicle_km']:.2f} | within 2 s of a crossing: TTC<=1.5 {rows[-3]['cross_conflict_frac_ttc1.5']*100:.1f}% (base {rows[-3]['base_conflict_frac_ttc1.5']*100:.1f}%) accel>=2 {rows[-3]['cross_accel_frac_2.0']*100:.1f}% (base {rows[-3]['base_accel_frac_2.0']*100:.1f}%) turn {rows[-3]['cross_turn_frac_20deg']*100:.1f}% any {rows[-3]['cross_any_frac']*100:.1f}% (base {rows[-3]['base_any_frac']*100:.1f}%) | pairs TTC<=3 s spanning a boundary {100*(base['pairs_cross_locale_frac_ttc3.0'] or 0):.1f}%", flush=True)
    json.dump({"cache": os.path.basename(a.cache), "net": os.path.basename(a.net), "D_m": a.D, "R_m": a.R, "samples": int(n), "tracks": int(len(starts)),
               "vehicle_km": dist_km, "track_s": track_s, "rows": rows}, open(a.out, "w"), indent=1)
    print("written", a.out, f"({time.time()-t0:.0f}s)")

if __name__ == "__main__":
    main()
