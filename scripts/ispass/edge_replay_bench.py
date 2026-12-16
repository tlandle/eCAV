#!/usr/bin/env python
"""Isolated service time of the prediction-sharing edge service.

    python scripts/ispass/edge_replay_bench.py <dump directory> [--reps 3] [--skip 20] [--out result.json]

A run with the edge option input_dump=<directory> records, per invocation and edge, the detections handed to the
tracker, the trajectories handed to the predictor and the tracking and prediction times measured in the run
(<directory>/edge<k>/t<tick>.pkl). This script replays those records through the same tracker (AB3DMOT with the
recorded configuration) and predictor (LinearPredictorManager) classes while no simulation runs, and reports per edge
the tracking and prediction time per invocation next to the times of the run. The tracker keeps its state across
invocations as in the run. Its identity updates from beacons that the edge manager applies between invocations are
not replayed, so the number of live tracks is reported for both.
"""
import argparse
import glob
import json
import os
import pickle
import sys
import time

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
for p in (ROOT, os.path.join(ROOT, "ecav"), os.path.join(ROOT, "scenario_runner")):
    sys.path.insert(0, p)

import numpy as np                                                    # noqa: E402
from easydict import EasyDict as edict                                # noqa: E402
from AB3DMOT_libs.model import AB3DMOT                                # noqa: E402
from ecav.core.prediction.linear_predictor_manager import LinearPredictorManager  # noqa: E402


def stats(v):
    a = np.asarray(v, float)
    if not a.size:
        return {"n": 0}
    return {"n": int(a.size), "mean": float(a.mean()), "p50": float(np.percentile(a, 50)), "p95": float(np.percentile(a, 95))}


def replay(edge_dir, skip):
    cfg = pickle.load(open(os.path.join(edge_dir, "config.pkl"), "rb"))
    files = sorted(glob.glob(os.path.join(edge_dir, "t*.pkl")))
    tracker = AB3DMOT(edict(dict(cfg["mot_cfg"])), cfg["mot_category"])
    predictor = LinearPredictorManager(num_future_steps=int(cfg["prediction_steps"]))
    rows = []
    for k, f in enumerate(files):
        r = pickle.load(open(f, "rb"))
        frames = [(s, pickle.loads(b)) for s, b in r["frames"] if b is not None]
        trajs = pickle.loads(r["trajs"])
        t_track = 0.0
        for src, dets in frames:
            t0 = time.perf_counter()
            tracker.track(dets, src)
            t_track += (time.perf_counter() - t0) * 1000.0
        t0 = time.perf_counter()
        preds = predictor.generate_predicted_trajectories(trajs, source_tick=r["source_tick"], publish_tick=r["tick"])
        t_pred = (time.perf_counter() - t0) * 1000.0
        if k >= skip:
            rows.append((t_track, t_pred, r["track_ms"], r["predict_ms"], len(tracker.trackers), r["trackers"],
                         r["tracks"], len(preds), max((len(d["dets"]) for _, d in frames), default=0)))
    return cfg, rows


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("dump")
    ap.add_argument("--reps", type=int, default=3)
    ap.add_argument("--skip", type=int, default=20, help="invocations left out at the start of each edge")
    ap.add_argument("--out")
    a = ap.parse_args()
    out = {"dump": os.path.abspath(a.dump), "reps": a.reps, "skip": a.skip, "edges": {}}
    for edge_dir in sorted(glob.glob(os.path.join(a.dump, "edge*"))):
        name = os.path.basename(edge_dir)
        reps = []
        for _ in range(a.reps):
            cfg, rows = replay(edge_dir, a.skip)
            reps.append(rows)
        if not reps or not reps[0]:
            print(f"{name}: no invocation after the first {a.skip}")
            continue
        r = np.asarray(reps, float)                                   # [rep, invocation, column]
        iso_track, iso_pred = r[:, :, 0].mean(axis=0), r[:, :, 1].mean(axis=0)
        run_track, run_pred = r[0, :, 2], r[0, :, 3]
        e = {"vehicles": cfg.get("vehicles"), "rsus": cfg.get("rsus"), "invocations": int(r.shape[1]),
             "isolated_track_ms": stats(iso_track), "isolated_predict_ms": stats(iso_pred),
             "isolated_total_ms": stats(iso_track + iso_pred),
             "run_track_ms": stats(run_track), "run_predict_ms": stats(run_pred), "run_total_ms": stats(run_track + run_pred),
             "live_tracks_replay_mean": float(r[0, :, 4].mean()), "live_tracks_run_mean": float(r[0, :, 5].mean()),
             "published_tracks_run_mean": float(r[0, :, 6].mean()), "predictions_replay_mean": float(r[0, :, 7].mean()),
             "detections_per_frame_mean": float(r[0, :, 8].mean()),
             "isolated_total_ms_by_rep": [float((x[:, 0] + x[:, 1]).mean()) for x in r]}
        out["edges"][name] = e
        print("%s: %d invocations | live tracks run %.1f replay %.1f, published %.1f, detections per frame %.1f | "
              "isolated tracking %.1f + prediction %.1f = %.1f ms (p95 %.1f) | in the run %.1f + %.1f = %.1f ms (p95 %.1f)" % (
                  name, e["invocations"], e["live_tracks_run_mean"], e["live_tracks_replay_mean"], e["published_tracks_run_mean"],
                  e["detections_per_frame_mean"], e["isolated_track_ms"]["mean"], e["isolated_predict_ms"]["mean"],
                  e["isolated_total_ms"]["mean"], e["isolated_total_ms"]["p95"], e["run_track_ms"]["mean"],
                  e["run_predict_ms"]["mean"], e["run_total_ms"]["mean"], e["run_total_ms"]["p95"]))
    if a.out:
        with open(a.out, "w") as f:
            json.dump(out, f, indent=1)


if __name__ == "__main__":
    main()
