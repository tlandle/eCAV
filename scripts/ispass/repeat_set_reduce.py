#!/usr/bin/env python3
"""Repeats of one seed with camera and LiDAR perception: what differs between the runs.

    python scripts/ispass/repeat_set_reduce.py --root <checkout>/experiment_results/scp_colu60 --glob 'ispass_rpt*_onboard_n1' [--run 2] [--json out.json]

Every stamp holds the same repetition (--run, default 1) of one cell, run with SENSOR_FRAME_TRACE=1 and COLUMN_TRACE=1 (column_sweep.sh).
Sensor data, per detector call in order (the [SENSOR-TRACE] line: simulator frame and digest of each camera image, of
the LiDAR sweep, and of the detector's boxes), every run against the first:
  current       all five sensor frames are of the simulator frame of the call
  frames equal  the runs use the same simulator frame numbers in the call
  cameras, lidar, detector output identical
  detector output identical when all four camera images are identical
Driving, per vehicle position, from column_trace.csv, the [SYNC LAUNCH] line and simulation_metrics.json:
  launch step and lead of the crossing car, brake start (first of three consecutive ticks with brake >= 0.5, seconds
  after the launch), position difference to the first run (RMS and maximum), collided (binary).
"""
import argparse
import ast
import csv
import glob
import json
import os
import re

import numpy as np

PAT = re.compile(r"\[SENSOR-TRACE\] id=(\S+) world_frame=(\d+) cams=(\[.*?\]) lidar=(\(.*?\)) yolo=(\w+)")
DT = 0.05


def load(stamp_dir, run=1):
    f = glob.glob(os.path.join(stamp_dir, "**", "run_%d" % run, "runner_stdout.txt"), recursive=True)
    if not f:
        return None
    rd = os.path.dirname(f[0])
    if not os.path.exists(os.path.join(rd, "simulation_metrics.json")):     # run in progress
        return None
    log = open(f[0], errors="ignore").read()
    calls = {}
    for m in PAT.finditer(log):
        calls.setdefault(m.group(1), []).append((int(m.group(2)), ast.literal_eval(m.group(3)), ast.literal_eval(m.group(4)), m.group(5)))
    order = sorted(calls, key=lambda k: int(k) if k.isdigit() else 0)
    ms = re.search(r"\[SYNC LAUNCH\] step=(\d+)", log)
    ml = re.search(r"\[SYNC LAUNCH\] lead ([\d.]+) s", log)
    tr = {}
    p = os.path.join(rd, "evaluation_output", "column_trace.csv")
    if os.path.exists(p):
        for r in csv.DictReader(open(p)):
            tr.setdefault(int(r["index"]), []).append((int(r["step"]), float(r["x"]), float(r["y"]), float(r["speed_mps"]), float(r["brake"])))
    met = json.load(open(os.path.join(rd, "simulation_metrics.json")))
    hit = {}
    for vid, v in met.get("vehicles", {}).items():
        n = v.get("collisions", v.get("collision_count", 0))
        hit[str(vid)] = int((n if not isinstance(n, (list, dict)) else len(n)) > 0)
    return dict(dir=rd, calls=[calls[k] for k in order], ids=order, launch=int(ms.group(1)) if ms else None,
                lead=float(ml.group(1)) if ml else None, trace=tr, collisions=int(met.get("collision_count", 0)), hit=hit,
                error=("Traceback" in log))


def brake_start(rows, launch):
    b = [(s, br) for s, _, _, _, br in rows if launch is None or s >= launch]
    for i in range(len(b) - 2):
        if b[i][1] >= 0.5 and b[i + 1][1] >= 0.5 and b[i + 2][1] >= 0.5:
            return (b[i][0] - (launch or 0)) * DT
    return float("nan")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--root", required=True)
    ap.add_argument("--glob", required=True)
    ap.add_argument("--json", default=None)
    ap.add_argument("--run", type=int, default=1, help="repetition of every stamp to compare (default 1)")
    a = ap.parse_args()
    stamps = sorted(glob.glob(os.path.join(a.root, a.glob)))
    runs = [(os.path.basename(s), load(s, a.run)) for s in stamps]
    runs = [(n, r) for n, r in runs if r is not None]
    ref_name, ref = runs[0]
    npos = len(ref["trace"])
    print("%d runs, %d vehicles, reference %s, detector calls per vehicle in the reference %s" % (len(runs), npos, ref_name, [len(c) for c in ref["calls"]]))
    out = []
    for name, r in runs:
        cur = tot = feq = ceq = leq = yeq = yeq_c = ncalls = 0
        first_cam = first_yolo = None
        for vi, calls in enumerate(r["calls"]):
            rc = ref["calls"][vi] if vi < len(ref["calls"]) else []
            for k, (wf, cams, lid, yo) in enumerate(calls):
                tot += 1
                cur += all(c[0] == wf for c in cams) and lid[0] == wf
                if k >= len(rc):
                    continue
                ncalls += 1
                wf0, cams0, lid0, yo0 = rc[k]
                feq += wf == wf0
                same_c = [c[1] for c in cams] == [c[1] for c in cams0]
                ceq += same_c; leq += lid[1] == lid0[1]; yeq += yo == yo0
                if same_c:
                    yeq_c += yo == yo0
                elif first_cam is None:
                    first_cam = k
                if yo != yo0 and first_yolo is None:
                    first_yolo = k
        row = dict(run=name, lead=r["lead"], launch=r["launch"], collisions=r["collisions"], error=r["error"], calls=tot, current=cur,
                   compared=ncalls, frames_equal=feq, cameras_identical=ceq, lidar_identical=leq, detector_identical=yeq,
                   detector_identical_given_cameras=(yeq_c, ceq), first_camera_difference_call=first_cam, first_detector_difference_call=first_yolo,
                   positions=[])
        for pos in sorted(r["trace"]):
            rows = r["trace"][pos]; rows0 = ref["trace"].get(pos, [])
            n = min(len(rows), len(rows0))
            d = np.array([np.hypot(rows[i][1] - rows0[i][1], rows[i][2] - rows0[i][2]) for i in range(n)]) if n else np.array([np.nan])
            vid = str(r["ids"][pos]) if pos < len(r["ids"]) else None
            row["positions"].append(dict(position=pos + 1, brake_start_s=brake_start(rows, r["launch"]), rms_m=float(np.sqrt(np.mean(d ** 2))),
                                         max_m=float(np.max(d)), first_diff_step=int(np.argmax(d > 0.05)) if (d > 0.05).any() else None,
                                         collided=r["hit"].get(vid) if vid else None, ticks=len(rows)))
        out.append(row)
        pp = " | ".join("p%d brake %.2f s rms %.2f max %.2f m%s" % (p["position"], p["brake_start_s"], p["rms_m"], p["max_m"],
                                                                     " COLLIDED" if p["collided"] else "") for p in row["positions"])
        print("%s lead %s launch %s collisions %d | calls %d current %d | vs ref: frames equal %d/%d cameras %d lidar %d detector %d (given cameras %d/%d) "
              "first camera diff at call %s | %s" % (name, r["lead"], r["launch"], r["collisions"], tot, cur, feq, ncalls, ceq, leq, yeq, yeq_c, ceq, first_cam, pp))
    if a.json:
        json.dump(out, open(a.json, "w"), indent=1)
        print("wrote", a.json)


if __name__ == "__main__":
    main()
