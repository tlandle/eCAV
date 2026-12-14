#!/usr/bin/env python3
"""dense_split_perc.py <experiment_results> : per-vehicle mean duration of the perception step (detector call) in the
runs of the computation arm, against the execution time that the edge manager charged (composed_delay)."""
import glob, json, statistics as st, sys
ROOT = sys.argv[1]
for n in (8, 16):
    files = sorted(glob.glob(f"{ROOT}/scp_denseci/ispass_dnjci_onboard_n{n}/**/run_*/simulation_metrics.json", recursive=True))
    files = [f for f in files if "evaluation_output" not in f]
    firsts, others, charged, edge = [], [], [], []
    for f in files:
        m = json.load(open(f))
        v = m.get("vehicles", {})
        p = [(k, x.get("perception_mean_ms")) for k, x in v.items() if isinstance(x, dict) and x.get("perception_mean_ms") is not None]
        if p:
            vals = sorted(x[1] for x in p)
            firsts.append(vals[-1]); others += vals[:-1]

        def find(d, key, out):
            if isinstance(d, dict):
                for k, x in d.items():
                    if k == key: out.append(x)
                    else: find(x, key, out)
            elif isinstance(d, list):
                for x in d: find(x, key, out)
            return out
        for c in find(m, "composed_delay", []): charged.append(c["compute_ms_mean"])
        for k in ("tracking_ms_mean", "prediction_ms_mean", "edge_tracking_mean_ms", "edge_prediction_mean_ms"):
            for x in find(m, k, []): edge.append((k, x))
    print(f"{n:2d} vehicles, {len(files)} runs: slowest vehicle's perception step mean {st.mean(firsts):6.1f} ms [{min(firsts):.1f}, {max(firsts):.1f}] | "
          f"other vehicles mean {st.mean(others):5.1f} ms [{min(others):.1f}, {max(others):.1f}] | charged execution time mean {st.mean(charged):6.1f} ms | edge keys {edge[:4]}")
    if files:
        m = json.load(open(files[0]))
        print("   top-level keys:", [k for k in m.keys()][:30])
        for k in m:
            if k != "vehicles" and isinstance(m[k], dict):
                print("   ", k, "->", list(m[k].keys())[:25])
