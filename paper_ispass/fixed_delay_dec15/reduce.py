#!/usr/bin/env python3
"""reduce.py: fixed-delay experiment, I2V object sharing and prediction sharing. Per architecture and condition, runs
without a collision, successful runs and runs by added delay, for the set of Nov 20 (ispass_fid11, no service
occupancy) and for the rerun of Dec 15 (ispass_fid13, service occupancy on, detector term at the arrival), with the
largest delay at which at least nine of ten runs are free of a collision, and the timing terms of the rerun."""
import glob, json, statistics as st
OLD = "/home/atlas/TrafficSimulator_eCloud/ecloudsim_distributed_sandbox/experiment_results/scp_edge_late_fusion/ispass_fid11/speed_spd_70/baseline_default"
NEW = "/home/atlas/TrafficSimulator_eCloud/ecloudsim_distributed_sandbox/fidarr_wt/experiment_results/scp_edge_late_fusion/ispass_fid13/speed_spd_70/baseline_default"
LATS = (0, 800, 1200, 1500, 1800, 2100, 2400)


def find(d, key, out):
    if isinstance(d, dict):
        for k, v in d.items():
            if k == key: out.append(v)
            else: find(v, key, out)
    elif isinstance(d, list):
        for v in d: find(v, key, out)
    return out


for mgr, anch, name in (("mgr_infra_only", "anchoring_off", "I2V object sharing"), ("mgr_late_fusion", "anchoring_on", "prediction sharing")):
    for cond, pat in (("B computation only", "compute_delay-measured_lut_dl-False"), ("D combined", "compute_delay-measured_lut_dl-True")):
        for label, base in (("Nov 20", OLD), ("Dec 15", NEW)):
            cells, occ, det, comp, sup = [], [], [], [], []
            for lat in LATS:
                ms = [json.load(open(f)) for c in glob.glob(f"{base}/{mgr}/{anch}/lat_{lat}_*{pat}*") for f in sorted(glob.glob(c + "/run_*/simulation_metrics.json"))]
                nc = sum(1 for m in ms if not m.get("collision_count")); ok = sum(1 for m in ms if m.get("s_op") in (1, 1.0, True))
                cells.append((lat, nc, ok, len(ms)))
                for m in ms:
                    for c in find(m, "composed_delay", []):
                        comp.append(c.get("compute_ms_mean", 0)); det.append(c.get("detector_ms_mean", 0)); occ.append(c.get("occupancy_ms_mean", 0))
                    for o in find(m, "service_occupancy", []):
                        sup.append(100 * o.get("superseded_fraction", 0))
            thr = max([lat for lat, nc, ok, n in cells if n >= 10 and nc >= 9], default=None)
            thr_ok = max([lat for lat, nc, ok, n in cells if n >= 10 and ok >= 9], default=None)
            mean = lambda v: st.mean(v) if v else float("nan")
            print(f"{name:20s} {cond:19s} {label}: " + "  ".join(f"{nc}/{ok}/{n}" for lat, nc, ok, n in cells) +
                  f" | threshold {thr} (success {thr_ok}) | execution {mean(comp):.1f} ms, detector {mean(det):.1f}, occupancy {mean(occ):.1f}, superseded {mean(sup):.1f}%")
