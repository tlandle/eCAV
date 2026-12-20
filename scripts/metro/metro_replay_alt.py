#!/usr/bin/env python3
"""Metropolitan replay with alternative placement policies (sibling of
metro_replay.py; the landed engine is not modified).

Same partition, traces, cost curves, charging, admission and load-coupled
freshness as metro_replay.py. The five landed arms (warm, replall, delta_state,
delta_ready, reactive) are reproduced exactly under --ready_model landed; that
identity is the gate for reading any new arm (scripts/metro/alt_identity.py).

Arm syntax: name[:p1[:p2]]
  warm[:lead_s]        Khonsu as in the landed engine: constant-velocity
                       projection over the lead selects one destination; not
                       revised; replica expires after --replica_ttl_cycles.
                       lead_s overrides the computed lead (0.99 s).
  warmr[:lead_s]       the same trigger, re-evaluated every cycle: a changed
                       selection discards the old replica and prepares the new
                       destination; an expired replica can be prepared again.
  prox:<d_m>           proximity trigger: while the road user is within d of a
                       boundary of its own locale, the locale across that
                       boundary holds a prepared, predicted replica; discarded
                       when the road user leaves the band. One destination.
  proxv:<T_s>          proximity trigger with a speed-scaled band, d = max(5 m,
                       speed x T).
  replall[:band_m], delta_state[:band_m], delta_ready[:band_m]
                       the landed replication arms; band_m overrides --nb_m.
  dsel[:band_m[:lead_s]]
                       state-only replication to every neighbour in the band
                       (as delta_state) plus a prediction refresh only at the
                       destination the constant-velocity projection selects
                       within the lead.
  retain:<R_m>         history at the crossing (as reactive) while the source
                       keeps predicting the road user until the destination's
                       first forecast, as long as the road user is within R of
                       the boundary (the source still observes it there). The
                       source's prediction is charged to the source locale.
  reactive[:n]         history at the crossing; n overrides the cycles until the
                       destination's first forecast (default transfer + one
                       prediction cycle; n = 1 is an import predicted at once).
  oneshot[:lead_s]     Khonsu's trigger places the state at the selected
                       destination, which predicts only in the last cycles
                       before the projected crossing (within the readiness
                       delay), not in every cycle since the prepare.
  retaint:<H_s>        no state transfer: for H seconds after the crossing the
                       source stays the predictor, fed by detections the
                       destination forwards (one keyed update per cycle), while
                       the destination builds its own track; the forecast a
                       planner uses is older by the forwarding delay.
  warmra[:lead_s]      warmr with capacity-aware activation: the state is always
                       placed, the destination predicts on it in a cycle only if
                       that cycle's pass (base pass, owned tracks, speculative
                       predictions granted so far) stays within the deadline.
  dselra[:band[:lead]] dsel with the same capacity-aware activation.
  warmp:<d_m>[:lead_s] warmr whose selection falls back to proximity: when the
                       constant-velocity projection names no destination within
                       the lead and the road user is within d of a boundary of
                       its own locale, the locale across that boundary is
                       selected. One destination, revisable.
  warm2:<d_m>[:lead_s] two destinations: the constant-velocity selection and the
                       locale across the nearest boundary within d are both
                       prepared and predicted while named (one replica when the
                       two agree).

--ready_model landed   a replica present in the entered locale gives a forecast
                       at the crossing cycle whatever its install time (the
                       landed engine).
--ready_model timed    a replica gives a forecast from install + transfer + one
                       prediction cycle (the delay the landed engine charges a
                       reactive import), so a late prepare is late for every arm.
--cost_scale s         multiplies every measured per-operation cost (compute
                       utilization axis of the contention sweep).

Per-arm additions in the JSON under "alt": crossing outcomes (replica present
in the entered locale, wrong destination, expired, unprepared), revisions,
prepare lead percentiles, prepares and refreshes per crossing.
"""
import argparse, json, math, os, sys, time, hashlib, pickle
from array import array
from collections import deque, defaultdict
import numpy as np
from scipy.spatial import cKDTree
import sumolib
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import pneuma_survey as ps
from metro_replay import Costs, load_pneuma, load_fcd, CYCLE, SLACK_MS

LANDED = ("warm", "replall", "delta_state", "delta_ready", "reactive")
KNOWN = LANDED + ("warmr", "prox", "proxv", "dsel", "retain", "oneshot", "retaint", "warmra", "dselra", "warmp", "warm2")

def parse_arm(spec):
    p = spec.split(":"); name = p[0]
    if name not in KNOWN: raise SystemExit(f"unknown arm {spec}")
    return name, [float(v) for v in p[1:]]

def load_traces(args, net, tree):
    """Parsed traces cached beside the outputs (the 1.7 GB FCD parse is ~2 min)."""
    if args.cache_dir:
        os.makedirs(args.cache_dir, exist_ok=True)
        cp = os.path.join(args.cache_dir, os.path.basename(args.trace) + f".mr{args.max_rows}.traces.pkl")
        if os.path.exists(cp) and os.path.getmtime(cp) >= os.path.getmtime(args.trace):
            return pickle.load(open(cp, "rb"))
    traces = load_fcd(args.trace, tree) if args.trace.endswith(".xml") else load_pneuma(args.trace, net, tree, max_rows=args.max_rows)
    if args.cache_dir:
        tmp = cp + f".tmp{os.getpid()}"; pickle.dump(traces, open(tmp, "wb"), protocol=4); os.replace(tmp, cp)
    return traces

def run(args):
    t0 = time.time()
    net = sumolib.net.readNet(args.net, withInternal=False)
    P = ps.partition(net); tree = cKDTree(np.c_[P["X"], P["Y"]])
    grp = ps.tile_anchors(P["anchors"], args.tile)
    lab_of_pt = np.array([grp.get(l, -1) for l in P["LAB"]])
    L = len(set(v for v in grp.values() if v >= 0))
    _ids = sorted(P["anchors"]); _x0 = min(P["anchors"][i][0] for i in _ids); _y0 = min(P["anchors"][i][1] for i in _ids)
    locale_tile = {}
    for i in _ids:
        g = grp.get(i, -1)
        if g >= 0 and g not in locale_tile: locale_tile[g] = (int((P["anchors"][i][0] - _x0) // args.tile), int((P["anchors"][i][1] - _y0) // args.tile))
    b_pts, b_loc = [], []; nbrs = defaultdict(set)
    for key, (ja, jb, xy, ln) in P["roads"].items():
        ga, gb = grp.get(ja, -1), grp.get(jb, -1)
        if ga != gb and ga >= 0 and gb >= 0: b_pts.append(xy); b_loc.append((ga, gb)); nbrs[ga].add(gb); nbrs[gb].add(ga)
    b_tree = cKDTree(np.array(b_pts))
    nbrs_topo = {k: set(v) for k, v in nbrs.items()}
    costs = Costs(args.costs)
    if args.cost_scale != 1.0:
        s_ = args.cost_scale
        for op, (xs_, ys_, fx_, pr_) in list(costs.curve.items()):
            costs.curve[op] = (xs_, [y * s_ for y in ys_], fx_ * s_, pr_ * s_)
    traces = load_traces(args, net, tree)
    if args.subsample and args.subsample < len(traces):
        rng = np.random.default_rng(args.seed); traces = [traces[i] for i in sorted(rng.choice(len(traces), args.subsample, replace=False))]
    kmin = min(int(t[1][0]) for t in traces); kmax = max(int(t[1][-1]) for t in traces)
    ncyc = kmax - kmin + 1
    seqs = {}
    for tid, k5, x5, y5, on, i5 in traces:
        labs = np.where(on, lab_of_pt[i5], -1)
        vx = np.gradient(x5, k5 * CYCLE) if len(k5) > 1 else np.zeros_like(x5); vy = np.gradient(y5, k5 * CYCLE) if len(k5) > 1 else np.zeros_like(y5)
        db, ib = b_tree.query(np.c_[x5, y5])
        seqs[tid] = (k5 - kmin, labs, x5, y5, vx, vy, db, ib)
    seen_b = set()
    for tid, (kk, labs, xs, ys, vxs, vys, dbs, ibs) in seqs.items():
        seen_b.update(set(ibs[dbs <= 30.0].tolist()))
    if args.nbr_mode == "observed":
        nbrs = defaultdict(set)
        for j in seen_b:
            ga, gb = b_loc[j]; nbrs[ga].add(gb); nbrs[gb].add(ga)
    deg_topo = float(np.mean([len(v) for v in nbrs_topo.values()])) if nbrs_topo else 0.0
    deg_used = float(np.mean([len(v) for v in nbrs.values()])) if nbrs else 0.0
    print(f"partition L={L}, boundaries {len(b_pts)} (observed {len(seen_b)}), degree topological {deg_topo:.2f} used({args.nbr_mode}) {deg_used:.2f}, tracks {len(traces)}, cycles {ncyc} ({time.time()-t0:.0f}s)", flush=True)
    xfer_s = args.xfer_ms / 1000.0; fold = 3 * CYCLE; lead = min(2.5, max(fold + 0.35, xfer_s + fold + 0.35))
    lead_cycles = int(round(lead / CYCLE)); nb_m = args.nb_m; tau = args.tau
    xc = int(math.ceil(xfer_s / CYCLE)); late_cycles = xc + 3; rd = 1 + xc
    landed = args.ready_model == "landed"
    arms = [(spec,) + parse_arm(spec) for spec in args.arms.split(",")]
    # constant-velocity exit per track-cycle, once for the longest lead any arm uses:
    # first step s (1..S_MAX) at which the projected point lies on the network in a
    # locale other than the road user's own, and that locale (the landed scalar loop).
    S_MAX = lead_cycles
    for spec, name, prm in arms:
        if name in ("warm", "warmr", "oneshot", "warmra") and prm: S_MAX = max(S_MAX, int(round(prm[0] / CYCLE)))
        if name in ("dsel", "dselra", "warmp", "warm2") and len(prm) > 1: S_MAX = max(S_MAX, int(round(prm[1] / CYCLE)))
    need_ex = any(name in ("warm", "warmr", "dsel", "oneshot", "warmra", "dselra", "warmp", "warm2") for _, name, _ in arms)
    EX = {}; SPD = {}
    for tid, (kk, labs, xs, ys, vxs, vys, dbs, ibs) in seqs.items():
        SPD[tid] = np.hypot(vxs, vys)
        if not need_ex: continue
        es = np.zeros(len(kk), dtype=np.int16); el = np.full(len(kk), -1, dtype=np.int32)
        for s in range(1, S_MAX + 1):
            todo = es == 0
            if not todo.any(): break
            px = xs[todo] + vxs[todo] * s * CYCLE; py = ys[todo] + vys[todo] * s * CYCLE
            d_, i_ = tree.query(np.c_[px, py]); lp = lab_of_pt[i_]
            hit = (d_ <= 15.0) & (lp >= 0) & (lp != labs[todo])
            idx = np.nonzero(todo)[0][hit]
            es[idx] = s; el[idx] = lp[hit]
        EX[tid] = (es, el)
    print(f"constant-velocity exits computed to {S_MAX} cycles ({time.time()-t0:.0f}s)", flush=True)
    owned = defaultdict(int)
    for tid, (kk, labs, xs, ys, vxs, vys, dbs, ibs) in seqs.items():
        for k, loc in zip(kk, labs):
            if loc >= 0: owned[(int(loc), int(k))] += 1
    _cross = _tc = 0; _nb = {20: 0, 30: 0, 50: 0}; _act = defaultdict(int)
    for tid, (kk, labs, xs, ys, vxs, vys, dbs, ibs) in seqs.items():
        valid = labs >= 0; _tc += int(valid.sum())
        _cross += int(((labs[1:] != labs[:-1]) & valid[1:] & valid[:-1]).sum())
        for r in _nb: _nb[r] += int((dbs[valid] <= r).sum())
        for k in kk[valid]: _act[int(k)] += 1
    _actv = np.array(sorted(_act.values())) if _act else np.zeros(1)
    trace_stats = {"crossing_rate_per_track_s_5hz": (_cross / (_tc * CYCLE)) if _tc else None,
                   "near_boundary_frac": {str(r): (_nb[r] / _tc if _tc else None) for r in _nb},
                   "active_tracks_p50": float(np.median(_actv)), "active_tracks_p95": float(np.percentile(_actv, 95)),
                   "vehicles_per_lane_km": (float(np.median(_actv) / P["lane_km"]) if P["lane_km"] > 0 else None), "lane_km": P["lane_km"]}
    _ov = np.array(list(owned.values())) if owned else np.zeros(1)
    _pl = np.zeros(L)
    for (loc, k), v in owned.items():
        if 0 <= loc < L: _pl[loc] += v
    per_locale_tracks_mean = (_pl / max(ncyc, 1)).tolist()
    owned_stats = {"p50": float(np.median(_ov)), "p95": float(np.percentile(_ov, 95)), "max": int(_ov.max()), "locale_cycles_with_tracks": int(len(owned))}
    K_ADMIT = None; K_PATTERN = None; K_DEPLOYED_CYCLE = None
    if args.admit_budget_ms > 0:
        K_PATTERN = max([n for n in range(1, 2000) if costs.predict_call_pattern(n, cap=args.cap, pad=args.pad_isolated) <= args.admit_budget_ms] or [1])
        K_single = max([n for n in range(1, 2000) if costs.ms("predict", n) <= args.admit_budget_ms] or [1])
        def calls_for(K):
            iso = costs.ms("predict", 2 if args.pad_isolated else 1); rest = costs.ms("predict", K - 1) if K > 1 else 0.0
            per = [(iso - 25.0) / (2 if args.pad_isolated else 1)] + ([(rest - 25.0) / (K - 1)] if K > 1 else [])
            return iso + rest, float(np.mean(per))
        K, seen, seq = 1, {}, []
        for it in range(50):
            pred_ms, avg = calls_for(K); budget = max(5.0, args.deadline_ms - (args.pre_pred_ms + pred_ms))
            seq.append(K)
            Kn = max(int((budget - 25.0) / max(avg, 0.1)), 1)
            if Kn in seen and seen[Kn] >= 0:
                cyc = seq[seen[Kn]:]; K_DEPLOYED_CYCLE = sorted(set(cyc)); break
            seen[Kn] = len(seq); K = Kn
        if K_DEPLOYED_CYCLE is None: K_DEPLOYED_CYCLE = [K]
        K_DEPLOYED = int(round(np.mean(K_DEPLOYED_CYCLE)))
        K_ADMIT = args.k_admit if args.k_admit > 0 else {"single": K_single, "pattern": K_PATTERN, "deployed": K_DEPLOYED}[args.admit_rule]
    def admitted(no): return no if K_ADMIT is None else min(no, K_ADMIT)
    _ratio = np.array([min(1.0, admitted(v) / v) for v in _ov if v > 0]) if K_ADMIT else np.ones(1)
    owned_stats.update({"K_admit": K_ADMIT, "K_admit_cap_pattern": K_PATTERN, "K_deployed_cycle": K_DEPLOYED_CYCLE if args.admit_budget_ms > 0 else None, "admit_rule": args.admit_rule, "admit_budget_ms": args.admit_budget_ms,
                        "admission_ratio_p50": float(np.median(_ratio)), "admission_ratio_p95_low": float(np.percentile(_ratio, 5)), "admission_ratio_mean": float(_ratio.mean())})
    print(f"N_owned per locale-cycle: p50 {owned_stats['p50']:.0f} p95 {owned_stats['p95']:.0f} max {owned_stats['max']} | K_admit={K_ADMIT} ({args.admit_rule} rule, budget {args.admit_budget_ms} ms) cost_scale {args.cost_scale} ready_model {args.ready_model}", flush=True)
    _single_owned0 = (args.admit_rule == "single" and K_ADMIT is not None)
    def _owned_pass0(na):
        if not na: return 0.0
        return costs.ms("predict", na) if _single_owned0 else costs.predict_call_pattern(na, cap=args.cap, pad=args.pad_isolated)
    results = {}
    for spec, name, prm in arms:
        t_arm = time.time()
        granted = defaultdict(int); n_grant = 0; n_deny = 0
        def grant(dst, k):
            """Capacity-aware activation: one more speculative prediction at (dst, k) only if
            the pass (base pass + owned pass + the marginal charge of the speculative
            predictions granted so far plus this one) stays within the deadline."""
            na = admitted(owned.get((dst, k), 0)); g = granted[(dst, k)]
            add = costs.predict_call_pattern(na + g + 1, cap=args.cap, pad=args.pad_isolated) - costs.predict_call_pattern(na, cap=args.cap, pad=args.pad_isolated)
            if args.pre_pred_ms + _owned_pass0(na) + max(0.0, add) + args.grant_margin_ms <= args.deadline_ms:
                granted[(dst, k)] = g + 1; return True
            return False
        imp = defaultdict(int); dlt = defaultdict(int); prd = defaultdict(int); byts = defaultdict(float)
        cross_in = defaultdict(int)
        cross_n = 0; cross_prep_ok = 0; cross_prep_late = 0; cross_unprep = 0
        n_prep = 0; n_hit = 0; n_wrong = 0; n_expired = 0; n_noprep = 0; n_revised = 0; n_state_only = 0; n_retained = 0
        lead_obs = array("i")
        prepared_into = defaultdict(set); prepared_crossed = defaultdict(set)
        c_age = array("f"); c_own = array("i"); c_k = array("i"); c_since = array("i")
        a_lead_c = lead_cycles
        if name in ("warm", "warmr", "oneshot", "warmra") and prm: a_lead_c = int(round(prm[0] / CYCLE))
        if name in ("dsel", "dselra", "warmp", "warm2") and len(prm) > 1: a_lead_c = int(round(prm[1] / CYCLE))
        a_band = nb_m
        if name in ("replall", "delta_state", "delta_ready", "dsel", "dselra", "prox", "warmp", "warm2") and prm: a_band = prm[0]
        a_react = int(prm[0]) if (name == "reactive" and prm) else (1 + xc)
        a_Hc = int(round(prm[0] / CYCLE)) if name == "retaint" else 0
        a_T = prm[0] if name == "proxv" else None
        a_R = prm[0] if name == "retain" else None
        single_dst = name in ("warm", "warmr", "prox", "proxv", "oneshot", "warmra", "warmp")
        ttl = args.replica_ttl_cycles
        for tid, (kk, labs, xs, ys, vxs, vys, dbs, ibs) in seqs.items():
            exs, exl = EX.get(tid, (None, None)); spd = SPD[tid]
            replicas = {}; prepared_dst = None; prepare_cycle = None; last_sel_k = None
            owner = None; owner_since = None; forecast_ready_at = None; prev_owner_exists = False
            sel_cur = None; sel_since = None
            retain_src = None; retain_until = None; last_fresh = None
            pred_last = None; pred_dst = None; fwd_src = None; fwd_until = None
            for j in range(len(kk)):
                k = int(kk[j]); loc = int(labs[j])
                if loc < 0: continue
                # ---- crossing / ownership
                if owner is None or loc != owner:
                    prev = owner; owner = loc; owner_since = k; prev_owner_exists = prev is not None
                    if prev is not None:
                        cross_in[(loc, k)] += 1
                        if tid in prepared_into.get(loc, ()): prepared_crossed[loc].add(tid)
                        cross_n += 1
                        if name == "warm":      # landed registry counts, kept as written
                            if prepared_dst == loc and prepare_cycle is not None:
                                if k - prepare_cycle >= late_cycles: cross_prep_ok += 1
                                else: cross_prep_late += 1
                            else:
                                cross_unprep += 1
                        elif single_dst:
                            if loc in replicas and k - replicas[loc][0] >= late_cycles: cross_prep_ok += 1
                            elif loc in replicas: cross_prep_late += 1
                            else: cross_unprep += 1
                        # outcome of the crossing for the arm's placement
                        if loc in replicas:
                            n_hit += 1; lead_obs.append(k - replicas[loc][0])
                        elif single_dst and prepared_dst is not None and prepared_dst != loc: n_wrong += 1
                        elif single_dst and prepared_dst == loc: n_expired += 1
                        else: n_noprep += 1
                    # forecast availability at the new owner
                    retain_src = None
                    if prev is None:
                        forecast_ready_at = k + args.cold_cycles
                    elif name in ("warm", "warmr", "prox", "proxv", "replall", "delta_ready", "warmp", "warm2"):
                        if loc in replicas: forecast_ready_at = k if landed else max(k, replicas[loc][0] + rd)
                        else: forecast_ready_at = k + args.cold_cycles
                    elif name == "delta_state":
                        if loc in replicas: forecast_ready_at = (k + 1) if landed else max(k, replicas[loc][0] + xc) + 1
                        else: forecast_ready_at = k + args.cold_cycles
                    elif name == "dsel":
                        if loc in replicas and sel_cur == loc:
                            forecast_ready_at = k if landed else max(k, replicas[loc][0] + rd, sel_since)
                        elif loc in replicas:
                            forecast_ready_at = (k + 1) if landed else max(k, replicas[loc][0] + xc) + 1; n_state_only += 1
                        else: forecast_ready_at = k + args.cold_cycles
                    elif name in ("reactive", "retain"):
                        forecast_ready_at = k + a_react; imp[(loc, k)] += 1; byts[(loc, k)] += args.record_bytes
                        if name == "retain": retain_src = prev; retain_until = forecast_ready_at; last_fresh = k - 1
                    elif name in ("oneshot", "warmra", "dselra"):
                        # the state is in the entered locale; a forecast exists at the crossing only if the
                        # destination predicted on it in the last two cycles, else one prediction cycle later
                        if loc in replicas and pred_dst == loc and pred_last is not None and k - pred_last <= 2:
                            forecast_ready_at = max(k, replicas[loc][0] + rd)
                        elif loc in replicas:
                            forecast_ready_at = max(k, replicas[loc][0] + xc) + 1; n_state_only += 1
                        else: forecast_ready_at = k + args.cold_cycles
                    elif name == "retaint":
                        forecast_ready_at = k + args.cold_cycles          # the destination builds its own track
                        fwd_src = prev; fwd_until = k + a_Hc; last_fresh = k - 1
                    replicas = {}; prepared_dst = None; sel_cur = None; sel_since = None; pred_last = None; pred_dst = None
                # ---- consumption at the owner
                if forecast_ready_at is not None and k >= forecast_ready_at and not (fwd_src is not None and k < fwd_until and name == "retaint" and args.retaint_hold):
                    age = CYCLE; fwd_src = None
                elif retain_src is not None and k < retain_until:
                    if dbs[j] <= a_R:
                        age = CYCLE; last_fresh = k; prd[(retain_src, k)] += 1; n_retained += 1
                    else:
                        age = (k - last_fresh + 1) * CYCLE
                elif fwd_src is not None:
                    if k < fwd_until:
                        age = CYCLE + xfer_s; last_fresh = k; prd[(fwd_src, k)] += 1; dlt[(fwd_src, k)] += 1; byts[(fwd_src, k)] += args.delta_bytes; n_retained += 1
                    else:
                        age = (k - last_fresh + 1) * CYCLE + xfer_s
                else:
                    age = (k - owner_since + 1) * CYCLE + CYCLE
                c_age.append(age); c_own.append(owner); c_k.append(k); c_since.append((k - owner_since) if (prev_owner_exists and k - owner_since < 15) else -1)
                # ---- placement policy (work at locales that do not own the track)
                if name == "warm":
                    if prepared_dst is None:
                        es = exs[j]
                        if 0 < es <= a_lead_c:
                            exit_loc = int(exl[j])
                            prepared_dst = exit_loc; prepare_cycle = k; replicas[exit_loc] = (k, k)
                            imp[(exit_loc, k)] += 1; byts[(exit_loc, k)] += args.record_bytes
                            prepared_into[exit_loc].add(tid); n_prep += 1
                    for rl in list(replicas):
                        prd[(rl, k)] += 1
                        if k - replicas[rl][0] > ttl: del replicas[rl]
                elif name == "warm2":
                    es = exs[j]; want = set()
                    if 0 < es <= a_lead_c: want.add(int(exl[j]))
                    if dbs[j] <= a_band:
                        ga, gb = b_loc[ibs[j]]
                        if ga == owner: want.add(gb)
                        elif gb == owner: want.add(ga)
                    if want:
                        last_sel_k = k
                        for rl in list(replicas):
                            if rl not in want: del replicas[rl]; n_revised += 1
                        for nl in want:
                            if nl not in replicas:
                                replicas[nl] = (k, k); imp[(nl, k)] += 1; byts[(nl, k)] += args.record_bytes
                                prepared_into[nl].add(tid); n_prep += 1
                    elif replicas and k - last_sel_k > ttl:
                        replicas = {}
                    for rl in replicas: prd[(rl, k)] += 1
                elif name in ("warmr", "warmp"):
                    es = exs[j]; sel = int(exl[j]) if 0 < es <= a_lead_c else None
                    if sel is None and name == "warmp" and dbs[j] <= a_band:
                        ga, gb = b_loc[ibs[j]]
                        sel = gb if ga == owner else (ga if gb == owner else None)
                    if sel is not None:
                        last_sel_k = k
                        if sel != prepared_dst or sel not in replicas:
                            if prepared_dst is not None and sel != prepared_dst: n_revised += 1
                            replicas = {sel: (k, k)}; prepared_dst = sel; prepare_cycle = k
                            imp[(sel, k)] += 1; byts[(sel, k)] += args.record_bytes
                            prepared_into[sel].add(tid); n_prep += 1
                    elif prepared_dst is not None and k - last_sel_k > ttl:
                        replicas = {}; prepared_dst = None
                    for rl in replicas: prd[(rl, k)] += 1
                elif name == "oneshot":
                    es = exs[j]
                    if prepared_dst is None and 0 < es <= a_lead_c:
                        exit_loc = int(exl[j])
                        prepared_dst = exit_loc; prepare_cycle = k; replicas[exit_loc] = (k, k)
                        imp[(exit_loc, k)] += 1; byts[(exit_loc, k)] += args.record_bytes
                        prepared_into[exit_loc].add(tid); n_prep += 1
                    for rl in list(replicas):
                        if k - replicas[rl][0] > ttl: del replicas[rl]
                    if prepared_dst in replicas and 0 < es <= rd and int(exl[j]) == prepared_dst:
                        prd[(prepared_dst, k)] += 1; pred_last = k; pred_dst = prepared_dst
                elif name == "warmra":
                    es = exs[j]; sel = int(exl[j]) if 0 < es <= a_lead_c else None
                    if sel is not None:
                        last_sel_k = k
                        if sel != prepared_dst or sel not in replicas:
                            if prepared_dst is not None and sel != prepared_dst: n_revised += 1
                            replicas = {sel: (k, k)}; prepared_dst = sel; prepare_cycle = k
                            imp[(sel, k)] += 1; byts[(sel, k)] += args.record_bytes
                            prepared_into[sel].add(tid); n_prep += 1
                    elif prepared_dst is not None and k - last_sel_k > ttl:
                        replicas = {}; prepared_dst = None
                    for rl in replicas:
                        if grant(rl, k): prd[(rl, k)] += 1; pred_last = k; pred_dst = rl; n_grant += 1
                        else: n_deny += 1
                elif name in ("prox", "proxv"):
                    band = a_band if name == "prox" else max(5.0, spd[j] * a_T)
                    dst = None
                    if dbs[j] <= band:
                        ga, gb = b_loc[ibs[j]]
                        dst = gb if ga == owner else (ga if gb == owner else None)
                    if dst is None:
                        if prepared_dst is not None: replicas = {}; prepared_dst = None
                    else:
                        if dst != prepared_dst:
                            if prepared_dst is not None: n_revised += 1
                            replicas = {dst: (k, k)}; prepared_dst = dst; prepare_cycle = k
                            imp[(dst, k)] += 1; byts[(dst, k)] += args.record_bytes
                            prepared_into[dst].add(tid); n_prep += 1
                        prd[(dst, k)] += 1
                elif name in ("replall", "delta_state", "delta_ready"):
                    if dbs[j] <= a_band:
                        for nl in nbrs.get(owner, ()):
                            if nl not in replicas:
                                replicas[nl] = (k, k); imp[(nl, k)] += 1; byts[(nl, k)] += args.record_bytes
                                prepared_into[nl].add(tid)
                            elif name == "replall":
                                imp[(nl, k)] += 1; byts[(nl, k)] += args.record_bytes
                            else:
                                dlt[(nl, k)] += 1; byts[(nl, k)] += args.delta_bytes
                            if name in ("replall", "delta_ready"): prd[(nl, k)] += 1
                    else:
                        for rl in list(replicas):
                            if k - replicas[rl][0] > ttl: del replicas[rl]
                elif name in ("dsel", "dselra"):
                    es = exs[j]; sel = int(exl[j]) if 0 < es <= a_lead_c else None
                    if dbs[j] <= a_band:
                        for nl in nbrs.get(owner, ()):
                            if nl not in replicas:
                                replicas[nl] = (k, k); imp[(nl, k)] += 1; byts[(nl, k)] += args.record_bytes
                                prepared_into[nl].add(tid)
                            else:
                                dlt[(nl, k)] += 1; byts[(nl, k)] += args.delta_bytes
                    else:
                        for rl in list(replicas):
                            if rl != sel and k - replicas[rl][0] > ttl: del replicas[rl]
                    if sel is not None:
                        if sel not in replicas:
                            replicas[sel] = (k, k); imp[(sel, k)] += 1; byts[(sel, k)] += args.record_bytes
                            prepared_into[sel].add(tid)
                        if sel != sel_cur:
                            if sel_cur is not None: n_revised += 1
                            sel_cur = sel; sel_since = k; n_prep += 1
                        if name == "dsel": prd[(sel, k)] += 1
                        elif grant(sel, k): prd[(sel, k)] += 1; pred_last = k; pred_dst = sel; n_grant += 1
                        else: n_deny += 1
                    else:
                        sel_cur = None; sel_since = None
                # reactive, retain: nothing before the crossing
        # ---- per (locale, cycle) load in ms (as the landed engine)
        keys = set(imp) | set(dlt) | set(prd)
        load = {}; load_sa = {}; batch_sizes = []; displaced_frac = []
        for key in keys:
            base = costs.ms("create", imp.get(key, 0)) if imp.get(key, 0) else 0.0
            base += costs.ms("delta", dlt.get(key, 0)) if dlt.get(key, 0) else 0.0
            nr = prd.get(key, 0); no = owned.get(key, 0)
            p_sa = costs.predict_call_pattern(nr, cap=args.cap, pad=args.pad_isolated) if nr else 0.0
            na = admitted(no)
            p_mg = max(0.0, costs.predict_call_pattern(na + nr, cap=args.cap, pad=args.pad_isolated) - costs.predict_call_pattern(na, cap=args.cap, pad=args.pad_isolated)) if nr else 0.0
            if nr:
                batch_sizes.append(na + nr)
                if K_ADMIT is not None and no > 0:
                    displaced_frac.append(max(0, na + nr - K_ADMIT) / no if (na + nr) > K_ADMIT else 0.0)
            load_sa[key] = base + p_sa
            load[key] = base + (p_mg if args.charge == "marginal" else p_sa)
        pooled = np.zeros(L * ncyc)
        for (loc, k), ms in load.items():
            if 0 <= loc < L and 0 <= k < ncyc: pooled[loc * ncyc + k] = ms
        per_loc_max = max((ms for ms in load.values()), default=0.0)
        pooled_sa = np.zeros(L * ncyc)
        for (loc, k), ms in load_sa.items():
            if 0 <= loc < L and 0 <= k < ncyc: pooled_sa[loc * ncyc + k] = ms
        ages = np.frombuffer(c_age, dtype=np.float32).astype(float); c_own_a = np.frombuffer(c_own, dtype=np.int32); c_k_a = np.frombuffer(c_k, dtype=np.int32); c_since_a = np.frombuffer(c_since, dtype=np.int32)
        _single_owned = (args.admit_rule == "single" and K_ADMIT is not None)
        _pat_cache = {}
        def _owned_pass(na):
            if na not in _pat_cache: _pat_cache[na] = (costs.ms("predict", na) if _single_owned else costs.predict_call_pattern(na, cap=args.cap, pad=args.pad_isolated)) if na else 0.0
            return _pat_cache[na]
        RATE_STEPS = ((1.0, 1), (2.0, 2), (4.0, 4), (5.0, 5), (None, 10))
        def _p95_20(hist):
            s_ = sorted(hist); pos = 0.95 * (len(s_) - 1); lo = int(pos)
            return s_[lo] if lo + 1 >= len(s_) else s_[lo] + (s_[lo + 1] - s_[lo]) * (pos - lo)
        owned_pass_ms = np.zeros((L, ncyc))
        for (loc, k), no in owned.items():
            if 0 <= loc < L and 0 <= k < ncyc: owned_pass_ms[loc, k] = _owned_pass(admitted(no))
        T_all = args.pre_pred_ms + owned_pass_ms
        for (loc, k), ms in load.items():
            if 0 <= loc < L and 0 <= k < ncyc: T_all[loc, k] += ms
        last_exec = np.zeros((L, ncyc), dtype=np.int32); rate_of = np.ones((L, ncyc), dtype=np.int8); pass_ms_exec = []
        for loc in range(L):
            hist = deque(maxlen=20); rk = 1; since = 0; le = 0; Trow = T_all[loc]
            for k in range(ncyc):
                run_pass = True
                if rk > 1:
                    since += 1
                    if since < rk: run_pass = False
                    else: since = 0
                if run_pass:
                    le = k; hist.append(Trow[k]); pass_ms_exec.append(Trow[k])
                    if len(hist) >= 5:
                        p95 = _p95_20(hist)
                        for mult, r_ in RATE_STEPS:
                            if mult is None or p95 <= args.deadline_ms * mult: rk = r_; break
                last_exec[loc, k] = le; rate_of[loc, k] = rk
        ages_c = np.maximum(ages, (c_k_a - last_exec[c_own_a, c_k_a] + 1) * CYCLE) if len(ages) else ages
        rk_cons = rate_of[c_own_a, c_k_a] if len(ages) else np.ones(0, dtype=np.int8)
        _own_mask = owned_pass_ms > 0; rk_owned = rate_of[_own_mask]
        rate_dist = {str(r_): (float((rk_owned == r_).mean()) if rk_owned.size else None) for r_ in (1, 2, 4, 5, 10)}
        def within_w(w, a=ages):
            sel = a[(c_since_a >= 0) & (c_since_a < w)] if len(a) else a
            return (float((sel < tau).mean()) if len(sel) else None, int(len(sel)))
        w5, w10, w15 = within_w(5), within_w(args.postcross_w), within_w(15)
        w5c, w10c, w15c = within_w(5, ages_c), within_w(args.postcross_w, ages_c), within_w(15, ages_c)
        bytes_per_s = sum(byts.values()) / (ncyc * CYCLE) / max(L, 1)
        def _mp(vals):
            a = np.array(list(vals), dtype=float) if len(vals) else np.zeros(0)
            return {"mean": float(a.mean()) if a.size else None, "p95": float(np.percentile(a, 95)) if a.size else None, "p99": float(np.percentile(a, 99)) if a.size else None, "max": float(a.max()) if a.size else None, "n": int(a.size)}
        _ptc = [len(prepared_into[l]) for l in range(L)]
        _pc = sum(len(prepared_crossed[l]) for l in range(L)); _pi = sum(_ptc)
        _lo = np.frombuffer(lead_obs, dtype=np.int32) if len(lead_obs) else np.zeros(0, dtype=np.int32)
        alt = {"crossings": cross_n, "prepares": n_prep, "replica_in_entered_locale": n_hit, "wrong_destination": n_wrong, "expired_before_crossing": n_expired,
               "no_replica": n_noprep, "revisions": n_revised, "granted_predictions": n_grant, "denied_predictions": n_deny,
               "grant_frac": (n_grant / (n_grant + n_deny)) if (n_grant + n_deny) else None, "state_only_at_crossing": n_state_only, "retained_cycles": n_retained,
               "replica_frac": (n_hit / cross_n) if cross_n else None, "wrong_destination_frac": (n_wrong / cross_n) if cross_n else None,
               "lead_cycles_p5": float(np.percentile(_lo, 5)) if _lo.size else None, "lead_cycles_p50": float(np.median(_lo)) if _lo.size else None, "lead_cycles_p95": float(np.percentile(_lo, 95)) if _lo.size else None,
               "lead_lt_ready_frac": float((_lo < rd).mean()) if _lo.size else None,
               "imports_per_crossing": (sum(imp.values()) / cross_n) if cross_n else None, "deltas_per_crossing": (sum(dlt.values()) / cross_n) if cross_n else None,
               "refreshes_per_crossing": (sum(prd.values()) / cross_n) if cross_n else None,
               "late_prepare_frac": ((cross_prep_late + cross_unprep) / cross_n) if (single_dst and cross_n) else None,
               "unprepared_crossing_frac": (cross_unprep / cross_n) if (single_dst and cross_n) else None}
        instr = {"prepares_per_dest_cycle": _mp(imp.values()), "refreshes_per_dest_cycle": _mp(prd.values()),
                 "crossing_burst_per_locale_cycle": _mp(cross_in.values()),
                 "predicted_to_cross_per_locale": _mp(_ptc), "false_prep_frac": (1.0 - _pc / _pi) if _pi else None,
                 "prepared_tracks_total": _pi, "prepared_tracks_crossed": _pc,
                 "locale_cycles_with_imports": int(len(imp)), "locale_cycles_with_refreshes": int(len(prd)), "locale_cycles_total": int(L * ncyc),
                 "registry": {"prepares_per_dest_cycle": sum(imp.values()) / max(L * ncyc, 1), "prepare_cycle_frac": len(imp) / max(L * ncyc, 1),
                              "prepares_p95_given_any": _mp(imp.values())["p95"], "predicted_crossers_per_locale": float(np.mean(_ptc)) if _ptc else None,
                              "refreshes_per_dest_cycle": sum(prd.values()) / max(L * ncyc, 1), "refreshes_p95_given_any": _mp(prd.values())["p95"],
                              "crossing_burst_p95": _mp(cross_in.values())["p95"], "never_crossed_frac": (1.0 - _pc / _pi) if _pi else None,
                              "crossings": cross_n, "late_cycles": late_cycles,
                              "late_prepare_frac": ((cross_prep_late + cross_unprep) / cross_n) if (name == "warm" and cross_n) else None,
                              "unprepared_crossing_frac": (cross_unprep / cross_n) if (name == "warm" and cross_n) else None}}
        results[spec] = {"p95_load_frac": float(np.percentile(pooled, 95) / SLACK_MS), "p99_load_frac": float(np.percentile(pooled, 99) / SLACK_MS),
                         "mean_load_frac": float(pooled.mean() / SLACK_MS), "max_locale_cycle_frac": per_loc_max / SLACK_MS,
                         "p95_load_frac_standalone": float(np.percentile(pooled_sa, 95) / SLACK_MS), "charge": args.charge,
                         "displaced_owned_frac_mean": float(np.mean(displaced_frac)) if displaced_frac else None,
                         "displaced_owned_frac_p95": float(np.percentile(displaced_frac, 95)) if displaced_frac else None,
                         "batch_owned_plus_added_p50": float(np.median(batch_sizes)) if batch_sizes else None,
                         "batch_owned_plus_added_p95": float(np.percentile(batch_sizes, 95)) if batch_sizes else None,
                         "within_limit_frac": float((ages < tau).mean()) if len(ages) else None,
                         "within_limit_frac_400": float((ages < 0.4).mean()) if len(ages) else None,
                         "within_limit_postcross_frac": w10[0], "postcross_consumptions": w10[1], "postcross_w_cycles": args.postcross_w,
                         "within_limit_postcross_w5": w5[0], "within_limit_postcross_w15": w15[0],
                         "within_limit_postcross_coupled": w10c[0], "within_limit_postcross_coupled_w5": w5c[0], "within_limit_postcross_coupled_w15": w15c[0],
                         "within_limit_frac_coupled": float((ages_c < tau).mean()) if len(ages_c) else None,
                         "rate_k_frac_owned_locale_cycles": rate_dist, "rate_k_mean_at_consumption": float(rk_cons.mean()) if rk_cons.size else None,
                         "rate_k_frac_gt1_at_consumption": float((rk_cons > 1).mean()) if rk_cons.size else None,
                         "pass_ms_p95_executed": float(np.percentile(pass_ms_exec, 95)) if pass_ms_exec else None,
                         "pass_ms_p95_owned_only": float(np.percentile((args.pre_pred_ms + owned_pass_ms)[_own_mask], 95)) if _own_mask.any() else None,
                         "consumptions": int(len(ages)), "imports": int(sum(imp.values())), "deltas": int(sum(dlt.values())), "predict_replicas": int(sum(prd.values())),
                         "bytes_per_s_per_locale": bytes_per_s, "instrumentation": instr, "alt": alt,
                         "arm_name": name, "arm_params": prm}
        r = results[spec]
        print(f"{spec:16s} p95 load {r['p95_load_frac']*100:6.1f}% mean {r['mean_load_frac']*100:5.1f}%  post-crossing within {(r['within_limit_postcross_frac'] or 0)*100:5.1f}% COUPLED {(r['within_limit_postcross_coupled'] or 0)*100:5.1f}%  replica at crossing {(alt['replica_frac'] or 0)*100:5.1f}% wrong {(alt['wrong_destination_frac'] or 0)*100:4.1f}% lead p50 {alt['lead_cycles_p50']}  imports {r['imports']} deltas {r['deltas']} refreshes {r['predict_replicas']}  ({time.time()-t_arm:.0f}s)", flush=True)
    out = {"engine": "metro_replay_alt", "engine_md5": hashlib.md5(open(os.path.abspath(__file__), "rb").read()).hexdigest()[:8],
           "trace": os.path.basename(args.trace), "trace_sha": hashlib.sha256(open(args.trace, "rb").read(1 << 26)).hexdigest()[:16], "net": os.path.basename(args.net),
           "tile_m": args.tile, "L": L, "boundaries": len(b_pts), "boundaries_observed": len(seen_b), "degree_topological": deg_topo, "degree_used": deg_used, "nbr_mode": args.nbr_mode,
           "tracks": len(traces), "cycles": ncyc, "lead_s": lead, "nb_m": nb_m, "tau_s": tau, "xfer_ms": args.xfer_ms, "ready_model": args.ready_model, "ready_delay_cycles": rd, "cost_scale": args.cost_scale,
           "cost_source": costs.source, "cost_meta": costs.meta, "cap": args.cap, "pad_isolated": args.pad_isolated,
           "pre_pred_ms": args.pre_pred_ms, "deadline_ms": args.deadline_ms,
           "python_hash_seed": os.environ.get("PYTHONHASHSEED"), "tracks_per_locale": (trace_stats["active_tracks_p50"] / L) if L else None,
           "n_owned_per_locale_cycle": owned_stats, "trace_stats": trace_stats, "arms": results}
    json.dump(out, open(args.out, "w"), indent=1); print("written", args.out, f"({time.time()-t0:.0f}s)")

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--trace", required=True); ap.add_argument("--net", required=True); ap.add_argument("--out", required=True)
    ap.add_argument("--costs", required=True, help="microbench JSON (measured)")
    ap.add_argument("--arms", default=",".join(LANDED)); ap.add_argument("--tile", type=int, default=300)
    ap.add_argument("--nb_m", type=float, default=20.0)
    ap.add_argument("--nbr_mode", default="observed", choices=("observed", "topological"))
    ap.add_argument("--tau", type=float, default=0.3); ap.add_argument("--xfer_ms", type=float, default=40.0)
    ap.add_argument("--cold_cycles", type=int, default=4)
    ap.add_argument("--replica_ttl_cycles", type=int, default=25); ap.add_argument("--cap", type=int, default=1)
    ap.add_argument("--pad_isolated", type=int, default=1)
    ap.add_argument("--charge", default="marginal", choices=("marginal", "standalone"))
    ap.add_argument("--admit_budget_ms", type=float, default=92.0)
    ap.add_argument("--admit_rule", default="single", choices=("single", "pattern", "deployed"))
    ap.add_argument("--deadline_ms", type=float, default=130.0); ap.add_argument("--pre_pred_ms", type=float, default=38.0)
    ap.add_argument("--k_admit", type=int, default=0)
    ap.add_argument("--postcross_w", type=int, default=10)
    ap.add_argument("--record_bytes", type=float, default=2600.0); ap.add_argument("--delta_bytes", type=float, default=120.0)
    ap.add_argument("--subsample", type=int, default=None); ap.add_argument("--seed", type=int, default=0); ap.add_argument("--max_rows", type=int, default=None)
    ap.add_argument("--ready_model", default="timed", choices=("landed", "timed"))
    ap.add_argument("--cost_scale", type=float, default=1.0)
    ap.add_argument("--grant_margin_ms", type=float, default=0.0, help="headroom kept free by the capacity-aware arms")
    ap.add_argument("--retaint_hold", type=int, default=0, help="1 = the source stays the predictor for the whole retention time even after the destination's own forecast exists")
    ap.add_argument("--cache_dir", default="")
    run(ap.parse_args())

if __name__ == "__main__":
    main()
