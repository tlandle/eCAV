#!/usr/bin/env python3
"""One additional Athens-extension trace at a given departure period and seed
(no recalibration: the period is the controlled quantity; the measured active
count is written to the meta file). Same SUMO invocation as sumo_extension.py.
Usage: sumo_seeds.py --net athens_w3.net.xml --out DIR --label 3623 --period 0.1317 --seed 2 [--sim_s 900]
Env: SUMO_HOME set, sumo/duarouter on PATH."""
import argparse, json, os, sys, time
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import sumolib
import pneuma_survey as ps
from sumo_extension import run_sumo, active_count
ap = argparse.ArgumentParser()
ap.add_argument("--net", required=True); ap.add_argument("--out", required=True); ap.add_argument("--label", required=True)
ap.add_argument("--period", type=float, required=True); ap.add_argument("--seed", type=int, required=True); ap.add_argument("--sim_s", type=int, default=900)
a = ap.parse_args(); t0 = time.time(); os.makedirs(a.out, exist_ok=True)
net = sumolib.net.readNet(a.net, withInternal=False); P = ps.partition(net)
L = len(set(ps.tile_anchors(P["anchors"], 300).values()))
prefix = os.path.join(a.out, f"ext_L{L}_t{a.label}_s{a.seed}")
fcd = run_sumo(a.net, a.period, a.sim_s, a.seed, prefix, prefix + ".sumo.log")
med, p95 = active_count(fcd)
json.dump({"net": os.path.basename(a.net), "L_300m": L, "lane_km": P["lane_km"], "label": a.label, "period_s": a.period, "active_median": med, "active_p95": p95,
           "vehicles_per_lane_km": med / P["lane_km"], "sim_s": a.sim_s, "seed": a.seed, "fcd": os.path.basename(fcd),
           "note": "seed-1 calibrated period reused; calibrated extrapolation (SUMO demand on the real Athens network)"}, open(prefix + ".meta.json", "w"), indent=1)
for ext in (".rou.xml", ".trips.xml", ".rou.alt.xml"):
    if os.path.exists(prefix + ext): os.remove(prefix + ext)
print(f"{os.path.basename(fcd)}: period {a.period:.4f} s active median {med:.0f} p95 {p95:.0f} veh/lane-km {med/P['lane_km']:.2f} ({time.time()-t0:.0f}s)")
