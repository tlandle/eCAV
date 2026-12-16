#!/usr/bin/env python3
"""gatecheck.py <experiment_results/scp_edge_late_fusion>: gate of the fixed-delay rerun with service occupancy and
the detector term charged to the sources. Reference cell (stamp ispass_fid13ref, no option): occupancy off as in the
Nov 20 set. Gate cells (stamp ispass_fid13gate): occupancy on, detector term at the arrival, occupancy charge equal to
the execution time minus the detector term, run complete. One line per run, exit 0 only if every run passes."""
import glob, json, sys
ROOT = sys.argv[1]


def find(d, key, out):
    if isinstance(d, dict):
        for k, v in d.items():
            if k == key: out.append(v)
            else: find(v, key, out)
    elif isinstance(d, list):
        for v in d: find(v, key, out)
    return out


ok = True
for stamp, want_occ in (("ispass_fid13ref", False), ("ispass_fid13gate", True)):
    files = sorted(glob.glob(f"{ROOT}/{stamp}/**/run_*/simulation_metrics.json", recursive=True))
    files = [f for f in files if "evaluation_output" not in f]
    if not files:
        print(stamp, "no run"); ok = False
    for f in files:
        m = json.load(open(f))
        c = (find(m, "composed_delay", []) or [{}])[0]; o = (find(m, "service_occupancy", []) or [{}])[0]
        cell = f.split(stamp + "/")[1]
        mgr = "i2v" if "infra_only" in cell else "prediction sharing"
        lat = cell.split("/lat_")[1].split("_")[0]
        cond = "D" if "use_ns3_lut-True" in cell else "B"
        occ_on = bool(o.get("enabled"))
        comp, det, occ = c.get("compute_ms_mean", 0), c.get("detector_ms_mean", 0), c.get("occupancy_ms_mean", 0)
        good = (occ_on == want_occ) and comp > 0 and m.get("config_max_step") is not None
        if want_occ:
            good = good and c.get("detector_term_at") == "arrival" and occ > 0 and abs((comp - det) - occ) < 0.35 * comp
        ok = ok and good
        print(f"{stamp} {mgr:18s} {cond} lat {lat:>4s}: occupancy {'on' if occ_on else 'off'} | detector at {c.get('detector_term_at')} mean {det:.1f} ms | "
              f"execution {comp:.1f} (p95 {c.get('compute_ms_p95', float('nan')):.1f}) ms | occupancy charge {occ:.1f} (p95 {c.get('occupancy_ms_p95', float('nan')):.1f}) ms | "
              f"superseded {100 * o.get('superseded_fraction', 0):.1f}% | collisions {m.get('collision_count')} | s_op {m.get('s_op')} | {'pass' if good else 'FAIL'}")
sys.exit(0 if ok else 1)
