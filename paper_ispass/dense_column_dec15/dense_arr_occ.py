#!/usr/bin/env python3
"""dense_arr_occ.py <experiment_results>: per arm and size over all runs, the detector term at the arrival, the execution
time, the occupancy charge of the service (tracking and prediction), the share of invocations whose charge exceeds the
50 ms input period, and the share of inputs superseded. Mean over runs with the range of the run means."""
import glob, json, statistics as st, sys
ROOT = sys.argv[1]
ARMS = [("scp_denseta", "ispass_dnjta", "combined"), ("scp_denseca", "ispass_dnjca", "computation only")]


def find(d, key, out):
    if isinstance(d, dict):
        for k, v in d.items():
            if k == key: out.append(v)
            else: find(v, key, out)
    elif isinstance(d, list):
        for v in d: find(v, key, out)
    return out


for n in (8, 16):
    for root, stamp, name in ARMS:
        files = [f for f in sorted(glob.glob(f"{ROOT}/{root}/{stamp}_onboard_n{n}/**/run_*/simulation_metrics.json", recursive=True)) if "evaluation_output" not in f]
        rows = []
        for f in files:
            m = json.load(open(f)); c = (find(m, "composed_delay", []) or [{}])[0]; o = (find(m, "service_occupancy", []) or [{}])[0]
            rows.append((c.get("detector_ms_mean", 0), c.get("compute_ms_mean", 0), c.get("occupancy_ms_mean", 0), c.get("occupancy_ms_p95", 0),
                         100 * c.get("occupancy_over_50ms", 0), 100 * o.get("superseded_fraction", 0), c.get("detector_term_at"), c.get("compute_ms_p95", 0)))
        col = lambda i: [r[i] for r in rows]
        f3 = lambda v: f"{st.mean(v):6.1f} [{min(v):6.1f}, {max(v):6.1f}]"
        print(f"{n:2d} AVs, {name:16s}: runs {len(rows)} | term at {sorted(set(col(6)))} | detector {f3(col(0))} | execution {f3(col(1))} p95 {f3(col(7))} | "
              f"occupancy {f3(col(2))} p95 {f3(col(3))} | over 50 ms % {f3(col(4))} | superseded % {f3(col(5))}")
