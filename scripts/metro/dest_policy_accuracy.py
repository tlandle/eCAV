#!/usr/bin/env python3
"""Destination selection by trace-computable policies, by time before the crossing.

For every locale crossing in a trace and every lead L, the state of the road user
L seconds before the crossing is given to each policy, which names the locale or
locales to prepare. Same partition, tiling, trace loaders and 0.2 s grid as
metro_replay.py.

Policies
  cv        constant velocity: first other locale the straight projection enters
            within the horizon (the replay engine's selection rule).
  ca        constant longitudinal acceleration along the current heading
            (acceleration = speed change over the last 1 s; the projection stops
            where the speed reaches zero).
  ctrv      constant turn rate and speed (turn rate from the heading change over
            the last 1 s).
Kinematics are causal: velocity is the backward difference over one 0.2 s step,
heading is its direction (carried forward below 0.5 m/s). The replay engine's
selection uses a central difference, which includes the next sample.
  prox:<d>  every neighbouring locale with a boundary within d metres.
  topo      every other locale reachable along the directed road graph from the
            matched edge within max(speed x horizon, TOPO_MIN_M).
  oracle    the locale entered.

Per policy and lead: fraction of crossings with at least one locale named,
fraction where the entered locale is among them, mean number of locales named,
and for the single-destination policies the error of the estimated crossing time
(estimate minus true lead) where the destination is right.

Crossing classes (not exclusive, one row each plus "all"):
  turn     heading change of at least 20 degrees from 2 s before to 2 s after
  stopped  speed below 1 m/s at the decision time
  braking  longitudinal acceleration at or below -2 m/s^2 at the decision time
  straight none of the three
Lane changes and merges are not identified: the traces carry no lane index.
"""
import argparse, json, math, os, pickle, sys, time
from collections import defaultdict
import numpy as np
from scipy.spatial import cKDTree
import sumolib
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import pneuma_survey as ps
from metro_replay import load_pneuma, load_fcd, CYCLE

TOPO_MIN_M = 20.0
ON_NET_M = 15.0


def load_traces(args, net, tree):
    if args.cache_dir:
        cp = os.path.join(args.cache_dir, os.path.basename(args.trace) + ".mrNone.traces.pkl")
        if os.path.exists(cp) and os.path.getmtime(cp) >= os.path.getmtime(args.trace):
            return pickle.load(open(cp, "rb"))
    return load_fcd(args.trace, tree) if args.trace.endswith(".xml") else load_pneuma(args.trace, net, tree)


def edge_samples(net, tree, lab_of_pt, step=2.0):
    """Directed edges sampled every step metres: position, direction, offset, locale label."""
    edges = list(net.getEdges(withInternal=False)); eidx = {e.getID(): i for i, e in enumerate(edges)}
    X, Y, HX, HY, EI, OFF = [], [], [], [], [], []
    per_edge = []
    for i, e in enumerate(edges):
        sh = np.array(e.getShape(), dtype=float)[:, :2]
        d = np.r_[0.0, np.cumsum(np.hypot(np.diff(sh[:, 0]), np.diff(sh[:, 1])))]
        total = d[-1] if d[-1] > 0 else max(e.getLength(), 0.1)
        ss = np.arange(0.0, total + 1e-6, step)
        if len(ss) < 2: ss = np.array([0.0, total])
        xs = np.interp(ss, d, sh[:, 0]); ys = np.interp(ss, d, sh[:, 1])
        hx = np.gradient(xs); hy = np.gradient(ys); n = np.hypot(hx, hy); n[n == 0] = 1.0
        a = len(X)
        X.extend(xs); Y.extend(ys); HX.extend(hx / n); HY.extend(hy / n); EI.extend([i] * len(ss)); OFF.extend(ss)
        per_edge.append((a, a + len(ss), total))
    X = np.array(X); Y = np.array(Y)
    d_, i_ = tree.query(np.c_[X, Y]); lab = np.where(d_ <= ON_NET_M, lab_of_pt[i_], -1)
    out = [[eidx[o.getID()] for o in e.getOutgoing() if o.getID() in eidx] for e in edges]
    return dict(X=X, Y=Y, HX=np.array(HX), HY=np.array(HY), EI=np.array(EI), OFF=np.array(OFF), LAB=lab,
                per_edge=per_edge, out=out, tree=cKDTree(np.c_[X, Y]))


def topo_reach(E, e0, o0, budget, own, memo):
    key = (e0, int(o0 // 4), int(budget // 4), own)
    if key in memo: return memo[key]
    found = set(); stack = [(e0, o0, budget)]; seen = {}
    while stack:
        e, o, b = stack.pop()
        if seen.get(e, -1.0) >= b: continue
        seen[e] = b
        a, z, total = E["per_edge"][e]
        offs = E["OFF"][a:z]; labs = E["LAB"][a:z]
        m = (offs >= o) & (offs <= o + b)
        for l in np.unique(labs[m]):
            if l >= 0 and l != own: found.add(int(l))
        rest = b - (total - o)
        if rest > 0:
            for n in E["out"][e]: stack.append((n, 0.0, rest))
    memo[key] = found
    return found


def run(args):
    t0 = time.time()
    net = sumolib.net.readNet(args.net, withInternal=False)
    P = ps.partition(net); tree = cKDTree(np.c_[P["X"], P["Y"]])
    grp = ps.tile_anchors(P["anchors"], args.tile)
    lab_of_pt = np.array([grp.get(l, -1) for l in P["LAB"]])
    b_pts, b_loc = [], []
    for key, (ja, jb, xy, ln) in P["roads"].items():
        ga, gb = grp.get(ja, -1), grp.get(jb, -1)
        if ga != gb and ga >= 0 and gb >= 0: b_pts.append(xy); b_loc.append((ga, gb))
    b_tree = cKDTree(np.array(b_pts)); b_loc = np.array(b_loc)
    E = edge_samples(net, tree, lab_of_pt)
    traces = load_traces(args, net, tree)
    leads = [float(v) for v in args.leads.split(",")]; nL = [int(round(v / CYCLE)) for v in leads]
    prox_d = [float(v) for v in args.prox.split(",")]
    S = int(round(args.horizon / CYCLE)); nturn = int(round(2.0 / CYCLE))
    print(f"partition and edge samples ready, {len(traces)} tracks ({time.time()-t0:.0f}s)", flush=True)
    # one row per (crossing, lead)
    cols = defaultdict(list)
    for tid, k5, x5, y5, on, i5 in traces:
        if len(k5) < 3: continue
        labs = np.where(on, lab_of_pt[i5], -1)
        # causal kinematics: nothing after the decision sample is used
        n1 = int(round(1.0 / CYCLE)); m = len(k5)
        vx = np.zeros(m); vy = np.zeros(m)
        step1 = np.r_[False, np.diff(k5) == 1]
        vx[step1] = np.diff(x5)[step1[1:]] / CYCLE; vy[step1] = np.diff(y5)[step1[1:]] / CYCLE
        spd = np.hypot(vx, vy)
        hx = np.zeros(m); hy = np.zeros(m); last = (1.0, 0.0)
        for j in range(m):
            if spd[j] >= 0.5: last = (vx[j] / spd[j], vy[j] / spd[j])
            hx[j], hy[j] = last
        hdg = np.arctan2(hy, hx)
        acc = np.zeros(m); omega = np.zeros(m)
        for j in range(n1, m):
            if k5[j] - k5[j - n1] == n1:
                acc[j] = (spd[j] - spd[j - n1]) / (n1 * CYCLE)
                omega[j] = math.atan2(math.sin(hdg[j] - hdg[j - n1]), math.cos(hdg[j] - hdg[j - n1])) / (n1 * CYCLE)
        sspd = spd
        cj = np.nonzero((labs[1:] != labs[:-1]) & (labs[1:] >= 0) & (labs[:-1] >= 0) & (np.diff(k5) == 1))[0] + 1
        for j in cj:
            src, dst = int(labs[j - 1]), int(labs[j])
            a = max(0, j - nturn); z = min(len(k5) - 1, j + nturn)
            turn = abs(math.degrees(math.atan2(math.sin(hdg[z] - hdg[a]), math.cos(hdg[z] - hdg[a])))) if (k5[z] - k5[a]) == (z - a) else float("nan")
            for li, n in enumerate(nL):
                i = j - n
                if i < 0 or k5[j] - k5[i] != n or not np.all(labs[i:j] == src): continue
                cols["lead"].append(li); cols["src"].append(src); cols["dst"].append(dst)
                cols["x"].append(x5[i]); cols["y"].append(y5[i]); cols["vx"].append(vx[i]); cols["vy"].append(vy[i])
                cols["spd"].append(sspd[i]); cols["acc"].append(acc[i]); cols["hx"].append(hx[i]); cols["hy"].append(hy[i])
                cols["omega"].append(omega[i]); cols["turn"].append(turn)
    C = {k: np.array(v) for k, v in cols.items()}
    n = len(C["lead"])
    print(f"{n} (crossing, lead) samples ({time.time()-t0:.0f}s)", flush=True)
    if n == 0: raise SystemExit("no crossings")

    def project(kind):
        """First other locale entered and the step, for every sample."""
        es = np.zeros(n, dtype=np.int32); el = np.full(n, -1, dtype=np.int64)
        for s in range(1, S + 1):
            todo = es == 0
            if not todo.any(): break
            tt = s * CYCLE
            if kind == "cv":
                px = C["x"][todo] + C["vx"][todo] * tt; py = C["y"][todo] + C["vy"][todo] * tt
            elif kind == "ca":
                v0 = C["spd"][todo]; a = C["acc"][todo]
                ts = np.where(a < 0, np.minimum(tt, v0 / np.maximum(-a, 1e-6)), tt)
                dist = np.maximum(0.0, v0 * ts + 0.5 * a * ts * ts)
                px = C["x"][todo] + C["hx"][todo] * dist; py = C["y"][todo] + C["hy"][todo] * dist
            else:   # ctrv
                v0 = C["spd"][todo]; w = C["omega"][todo]; h0 = np.arctan2(C["hy"][todo], C["hx"][todo])
                small = np.abs(w) < 1e-3; ws = np.where(small, 1.0, w)
                px = C["x"][todo] + np.where(small, v0 * tt * np.cos(h0), v0 / ws * (np.sin(h0 + ws * tt) - np.sin(h0)))
                py = C["y"][todo] + np.where(small, v0 * tt * np.sin(h0), v0 / ws * (-np.cos(h0 + ws * tt) + np.cos(h0)))
            d_, i_ = tree.query(np.c_[px, py]); lp = lab_of_pt[i_]
            hit = (d_ <= ON_NET_M) & (lp >= 0) & (lp != C["src"][todo])
            idx = np.nonzero(todo)[0][hit]
            es[idx] = s; el[idx] = lp[hit]
        return es, el

    named = {}      # policy -> (named any, entered among named, number named, est step or None)
    for kind in ("cv", "ca", "ctrv"):
        es, el = project(kind)
        named[kind] = (es > 0, el == C["dst"], (es > 0).astype(float), es)
    for d in prox_d:
        hits = b_tree.query_ball_point(np.c_[C["x"], C["y"]], d)
        anyn = np.zeros(n, bool); ok = np.zeros(n, bool); cnt = np.zeros(n)
        for q, h in enumerate(hits):
            if not h: continue
            pr = b_loc[h]; own = C["src"][q]
            s = set(pr[pr[:, 0] == own, 1].tolist()) | set(pr[pr[:, 1] == own, 0].tolist())
            if s: anyn[q] = True; ok[q] = int(C["dst"][q]) in s; cnt[q] = len(s)
        named[f"prox:{d:g}"] = (anyn, ok, cnt, None)
    # road topology: match to a directed edge whose direction agrees with the heading
    dd, ii = E["tree"].query(np.c_[C["x"], C["y"]], k=8, distance_upper_bound=ON_NET_M)
    anyn = np.zeros(n, bool); ok = np.zeros(n, bool); cnt = np.zeros(n); memo = {}; unmatched = 0
    for q in range(n):
        best = -1
        for d_, i_ in zip(dd[q], ii[q]):
            if not np.isfinite(d_): break
            if E["HX"][i_] * C["hx"][q] + E["HY"][i_] * C["hy"][q] > 0.3: best = i_; break
        if best < 0:
            unmatched += 1; continue
        reach = topo_reach(E, int(E["EI"][best]), float(E["OFF"][best]), max(C["spd"][q] * args.horizon, TOPO_MIN_M), int(C["src"][q]), memo)
        if reach: anyn[q] = True; ok[q] = int(C["dst"][q]) in reach; cnt[q] = len(reach)
    named["topo"] = (anyn, ok, cnt, None)
    named["oracle"] = (np.ones(n, bool), np.ones(n, bool), np.ones(n), None)
    print(f"policies evaluated, topology unmatched {unmatched} of {n} ({time.time()-t0:.0f}s)", flush=True)

    turn = C["turn"] >= 20.0; stopped = C["spd"] < 1.0; braking = C["acc"] <= -2.0
    classes = {"all": np.ones(n, bool), "turn": turn, "stopped": stopped, "braking": braking, "straight": ~(turn | stopped | braking)}
    rows = []
    for li, L in enumerate(leads):
        ml = C["lead"] == li
        for cname, cm in classes.items():
            m = ml & cm; N = int(m.sum())
            if N == 0: continue
            for pol, (anyn, ok, cnt, es) in named.items():
                r = {"lead_s": L, "class": cname, "policy": pol, "crossings": N,
                     "named_frac": float(anyn[m].mean()), "entered_named_frac": float((ok & anyn)[m].mean()),
                     "wrong_only_frac": float((anyn & ~ok)[m].mean()), "mean_named": float(cnt[m].mean()),
                     "mean_unneeded": float((cnt - (ok & anyn))[m].mean())}
                if es is not None:
                    g = m & ok & anyn
                    if g.any():
                        err = es[g] * CYCLE - L
                        r.update({"t_err_p10_s": float(np.percentile(err, 10)), "t_err_p50_s": float(np.median(err)),
                                  "t_err_p90_s": float(np.percentile(err, 90)), "t_abs_err_p50_s": float(np.median(np.abs(err)))})
                rows.append(r)
    out = {"trace": os.path.basename(args.trace), "tile_m": args.tile, "horizon_s": args.horizon, "leads_s": leads,
           "samples": n, "topology_unmatched": unmatched, "rows": rows, "seconds": time.time() - t0}
    json.dump(out, open(args.out, "w"), indent=1)
    print(f"wrote {args.out} ({time.time()-t0:.0f}s)")
    for L in leads:
        print(f"lead {L:.1f} s, all crossings: policy | named | entered among named | wrong only | mean named | median crossing-time error (s)")
        for r in rows:
            if r["lead_s"] == L and r["class"] == "all":
                print(f"  {r['policy']:9s} | {r['named_frac']*100:5.1f}% | {r['entered_named_frac']*100:5.1f}% | {r['wrong_only_frac']*100:5.1f}% | {r['mean_named']:.2f} | {r.get('t_err_p50_s', float('nan')):+.2f}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--net", required=True); ap.add_argument("--trace", required=True); ap.add_argument("--out", required=True)
    ap.add_argument("--tile", type=float, default=300.0); ap.add_argument("--horizon", type=float, default=5.0)
    ap.add_argument("--leads", default="0.4,1.0,1.6,2.0,2.4"); ap.add_argument("--prox", default="10,20,50")
    ap.add_argument("--cache_dir", default="")
    run(ap.parse_args())


if __name__ == "__main__":
    main()
