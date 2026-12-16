#!/usr/bin/env python3
"""dense_split_timing.py <experiment_results> : timing terms that each sharing arm of the dense column applied, over
all runs per arm and size, from the edge manager's composed delay and service occupancy entries in
simulation_metrics.json (one file per run, the copy next to evaluation_output)."""
import glob, json, os, statistics as st, sys
ROOT = sys.argv[1]
ARMS = [("scp_denseta", "ispass_dnjta_onboard", "timed sharing"), ("scp_denseca", "ispass_dnjca_onboard", "computation only"),
        ("scp_denser", "ispass_dnjr_onboard", "radio only")]


def find(d, key, out):
    if isinstance(d, dict):
        for k, v in d.items():
            if k == key:
                out.append(v)
            else:
                find(v, key, out)
    elif isinstance(d, list):
        for v in d:
            find(v, key, out)
    return out


def rng(v):
    return "%6.1f [%6.1f, %6.1f]" % (st.mean(v), min(v), max(v)) if v else "     -"


for n in (8, 16):
    for root, stamp, name in ARMS:
        files = sorted(f for f in glob.glob(f"{ROOT}/{root}/{stamp}_n{n}/**/run_*/simulation_metrics.json", recursive=True)
                       if os.path.isdir(os.path.join(os.path.dirname(f), "evaluation_output")))
        modes, comp, p95, ul, dl, sup, occ = set(), [], [], [], [], [], set()
        for f in files:
            m = json.load(open(f))
            for c in find(m, "composed_delay", []):
                modes.add((c.get("mode"), c.get("lut_dl")))
                comp.append(c["compute_ms_mean"]); p95.append(c["compute_ms_p95"]); ul.append(c["ul_ms_mean"]); dl.append(c["dl_ms_mean"])
            o = find(m, "service_occupancy", [])
            occ.add(bool(o) and all(x.get("enabled") for x in o))
            sup += [100.0 * x["superseded_fraction"] for x in o]
        print(f"{n:2d} vehicles, {name:16s}: runs {len(files):2d} | mode, downlink table {sorted(modes, key=str)} | occupancy {sorted(occ)} | "
              f"execution ms mean {rng(comp)} p95 {rng(p95)} | uplink ms {rng(ul)} | downlink ms {rng(dl)} | superseded % {rng(sup)}")
