#!/usr/bin/env python3
"""Reduce runs with local computation timing (test_runner --local-compute, column_sweep.sh LOCAL_COMPUTE).

    python scripts/ispass/local_compute_reduce.py --root experiment_results/scp_colu60 <stamp cell> [<stamp cell> ...] [--ref <stamp cell>] [--json out.json]

A stamp cell is the directory name under the root, e.g. lct0_f50_onboard_n1. Per run of every cell, from
runner_stdout.txt ([LOCAL COMPUTE], [SYNC LAUNCH]), column_trace.csv and simulation_metrics.json:
  age of the visible detections in ticks (min, mean, max), processing time per call in ms (mean, 95th percentile, max),
  launch step and lead of the crossing car, brake start of the first vehicle (first of three consecutive ticks with
  brake >= 0.5, seconds after the launch), the planner's first predicted collision after the launch ([PRED COLLISION]:
  tick counted in [LOC] lines, ego position along the road, distance to the object), lowest speed after the launch,
  collided (binary), and with --ref the largest position difference of the first vehicle to the same run of the
  reference cell. The hazard columns are for runs with one vehicle (one process log).
"""
import argparse
import csv
import glob
import json
import os
import re

import numpy as np

DT = 0.05
HZ = re.compile(r"\[PRED COLLISION\].*?TTC=([\d.]+)s dist=([\d.]+)m.*?ego_pos=\(([-\d.]+),([-\d.]+)\)")
LC = re.compile(r"\[LOCAL COMPUTE\] v=(\S+) tick=(\d+) compute_ms=([-\d.]+) due=(\S+) visible_source=(\S+) new=(\d) age_ticks=(\S+) vehicles=(\d+)")


def runs(cell_dir):
    out = {}
    for f in glob.glob(os.path.join(cell_dir, "**", "run_*", "runner_stdout.txt"), recursive=True):
        rd = os.path.dirname(f)
        if not os.path.exists(os.path.join(rd, "simulation_metrics.json")):
            continue
        k = int(re.search(r"run_(\d+)$", rd).group(1))
        log = open(f, errors="ignore").read()
        ages, comp = {}, {}
        for m in LC.finditer(log):
            v = m.group(1)
            if m.group(7) != "None":
                ages.setdefault(v, []).append(int(m.group(7)))
            if float(m.group(3)) >= 0:
                comp.setdefault(v, []).append(float(m.group(3)))
        ms = re.search(r"\[SYNC LAUNCH\] step=(\d+)", log)
        ml = re.search(r"\[SYNC LAUNCH\] lead ([\d.]+) s", log)
        launch = int(ms.group(1)) if ms else None
        tr = {}
        p = os.path.join(rd, "evaluation_output", "column_trace.csv")
        if os.path.exists(p):
            for r in csv.DictReader(open(p)):
                tr.setdefault(int(r["index"]), []).append((int(r["step"]), float(r["x"]), float(r["y"]), float(r["speed_mps"]), float(r["brake"])))
        first = tr.get(0, [])
        b = [(s, br) for s, _, _, _, br in first if launch is None or s >= launch]
        brake = float("nan")
        for i in range(len(b) - 2):
            if b[i][1] >= 0.5 and b[i + 1][1] >= 0.5 and b[i + 2][1] >= 0.5:
                brake = (b[i][0] - (launch or 0)) * DT
                break
        hz_tick = hz_y = hz_dist = hz_ttc = None
        nloc, launched = 0, False
        for line in log.splitlines():
            if "[LOC]" in line:
                nloc += 1
            elif "[SYNC LAUNCH] step=" in line:
                launched = True
            elif launched and "[PRED COLLISION]" in line:
                m = HZ.search(line)
                if m:
                    hz_tick, hz_ttc, hz_dist, hz_y = nloc, float(m.group(1)), float(m.group(2)), float(m.group(4))
                    break
        post = [v for s_, _, _, v, _ in first if launch is None or s_ >= launch]
        met = json.load(open(os.path.join(rd, "simulation_metrics.json")))
        a = [x for v in ages.values() for x in v]; c = [x for v in comp.values() for x in v]
        out[k] = dict(run=k, lead=float(ml.group(1)) if ml else None, launch=launch, brake_start_s=brake, collided=int(met.get("focal_collisions", met.get("collision_count", 0)) > 0),
                      config=met.get("config_local_compute"), age_min=min(a) if a else None, age_mean=float(np.mean(a)) if a else None, age_max=max(a) if a else None,
                      compute_ms_mean=float(np.mean(c)) if c else None, compute_ms_p95=float(np.percentile(c, 95)) if c else None,
                      compute_ms_max=max(c) if c else None, calls=len(c), trace=first, error=("Traceback" in log),
                      hazard_tick=hz_tick, hazard_ego_y=hz_y, hazard_dist_m=hz_dist, hazard_ttc_s=hz_ttc, min_speed_mps=min(post) if post else None)
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--root", required=True)
    ap.add_argument("cells", nargs="+")
    ap.add_argument("--ref", default=None)
    ap.add_argument("--json", default=None)
    a = ap.parse_args()
    ref = runs(os.path.join(a.root, a.ref)) if a.ref else {}
    res = {}
    for cell in a.cells:
        rs = runs(os.path.join(a.root, cell))
        rows = []
        for k in sorted(rs):
            r = rs[k]
            if k in ref:
                n = min(len(r["trace"]), len(ref[k]["trace"]))
                d = [float(np.hypot(r["trace"][i][1] - ref[k]["trace"][i][1], r["trace"][i][2] - ref[k]["trace"][i][2])) for i in range(n)]
                r["max_diff_to_ref_m"] = max(d) if d else None
            r.pop("trace")
            rows.append(r)
        res[cell] = rows
        coll = sum(r["collided"] for r in rows)
        br = [r["brake_start_s"] for r in rows if r["brake_start_s"] == r["brake_start_s"]]
        ag = [r["age_mean"] for r in rows if r["age_mean"] is not None]
        cm = [r["compute_ms_mean"] for r in rows if r["compute_ms_mean"] is not None]
        hz = [r for r in rows if r["hazard_tick"] is not None]
        print("%-28s runs %2d collided %2d | first hazard tick %s ego y %s dist %s m | min speed %s | age ticks mean %s (max %s) | compute ms mean %s p95 %s | errors %d%s"
              % (cell, len(rows), coll, ("%d to %d" % (min(r["hazard_tick"] for r in hz), max(r["hazard_tick"] for r in hz))) if hz else "none",
                 ("%.1f" % np.mean([r["hazard_ego_y"] for r in hz])) if hz else "-", ("%.1f" % np.mean([r["hazard_dist_m"] for r in hz])) if hz else "-",
                 ("%.1f" % np.mean([r["min_speed_mps"] for r in rows if r["min_speed_mps"] is not None])) if rows else "-",
                 ("%.2f" % np.mean(ag)) if ag else "-", max((r["age_max"] for r in rows if r["age_max"] is not None), default="-"),
                 ("%.1f" % np.mean(cm)) if cm else "-", ("%.1f" % np.mean([r["compute_ms_p95"] for r in rows if r["compute_ms_p95"] is not None])) if cm else "-",
                 sum(r["error"] for r in rows),
                 (" | max difference to %s: %.2f m" % (a.ref, max(r.get("max_diff_to_ref_m") or 0.0 for r in rows))) if a.ref else ""))
    if a.json:
        json.dump(res, open(a.json, "w"), indent=1)
        print("wrote", a.json)


if __name__ == "__main__":
    main()
