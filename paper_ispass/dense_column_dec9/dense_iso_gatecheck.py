#!/usr/bin/env python3
"""dense_iso_gatecheck.py <experiment_results> <tmp dir>: check of the gate repetition of the two dense column arms
with the detector term recorded alone. Per arm and size: the run exists, the edge took the detector term from the
recorded file, the charged execution time is positive, the run has its full length and car 0 launched. Prints one
line per cell and exits 0 only if every cell passes."""
import glob, json, sys
ROOT, TMP = sys.argv[1], sys.argv[2]
ARMS = [("scp_denseti", "ispass_dnjti", "dnjti", "all timing terms"), ("scp_denseci", "ispass_dnjci", "dnjci", "execution time and occupancy")]
LEN = {8: 600, 16: 700}


def find(d, key, out):
    if isinstance(d, dict):
        for k, v in d.items():
            if k == key: out.append(v)
            else: find(v, key, out)
    elif isinstance(d, list):
        for v in d: find(v, key, out)
    return out


ok = True
for n in (8, 16):
    for root, stamp, short, name in ARMS:
        files = [f for f in sorted(glob.glob(f"{ROOT}/{root}/{stamp}_onboard_n{n}/**/run_*/simulation_metrics.json", recursive=True)) if "evaluation_output" not in f]
        if not files:
            print(f"{n:2d} vehicles, {name}: no run"); ok = False; continue
        m = json.load(open(files[0]))
        c = (find(m, "composed_delay", []) or [{}])[0]; o = (find(m, "service_occupancy", []) or [{}])[0]
        red = json.load(open(f"{TMP}/{short}_n{n}.json"))
        run = list(list(red.values())[0].values())[0]
        good = (c.get("detector_term") == "recorded_alone" and c.get("compute_ms_mean", 0) > 0 and run["ticks"] >= LEN[n] and run["launched"] >= 1)
        ok = ok and good
        print(f"{n:2d} vehicles, {name:30s}: runs {len(files)} | detector term {c.get('detector_term')} mean {c.get('detector_ms_mean', float('nan')):.1f} ms | "
              f"execution mean {c.get('compute_ms_mean', float('nan')):.1f} p95 {c.get('compute_ms_p95', float('nan')):.1f} ms | uplink {c.get('ul_ms_mean', 0):.1f} downlink {c.get('dl_ms_mean', 0):.1f} ms | "
              f"superseded {100 * o.get('superseded_fraction', float('nan')):.1f}% | ticks {run['ticks']} | cars launched {run['launched']} of {run['cars']} | "
              f"vehicles hit by a car {run['contact_with_car']} | {'pass' if good else 'FAIL'}")
sys.exit(0 if ok else 1)
