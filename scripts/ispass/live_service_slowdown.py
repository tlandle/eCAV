#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Wall-clock execution against simulated-time execution of one edge service while the simulation runs slower than
real time.

A simulation that runs k times slower than real time produces one service input per simulated step of 50 ms, which
is one input per 50*k ms of wall-clock time.

Arm W, wall clock. The live service of live_service_bench.py with its clients paced at one input per 50*k ms. An
invocation takes effect when it completes on the wall clock, as on a platform whose computation and communication
run in wall-clock time. Age and update rate are converted to simulated time (wall-clock time divided by k).

Arm S, simulated time. The barrier model of live_service_bench.py at the 50 ms step: admission, occupancy and delivery
on the simulated clock from the measured durations. It runs in logical time, so the slowdown does not enter. It is
measured before and after the wall-clock points of each N.

Same pipeline, inputs and GPU in both arms. Radio delay is zero.

Usage:
  python scripts/ispass/live_service_slowdown.py --stamp slow_gate --ns 8 --slowdowns 1 10 --sim-seconds 10
  python scripts/ispass/live_service_slowdown.py --stamp slow_full --ns 8 --slowdowns 1 2 10 50
"""
from __future__ import annotations

import argparse
import json
import os
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import live_service_bench as B   # noqa: E402

STEP_MS = 50.0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--stamp", default="slow_gate")
    ap.add_argument("--port", type=int, default=50873)
    ap.add_argument("--ns", type=int, nargs="+", default=[8])
    ap.add_argument("--slowdowns", type=float, nargs="+", default=[1, 2, 10, 50])
    ap.add_argument("--sim-seconds", type=float, default=30.0)
    ap.add_argument("--warm-sim-seconds", type=float, default=2.0)
    ap.add_argument("--workload", default="full", choices=["full", "fusion"])
    ap.add_argument("--frames", type=int, default=20)
    a = ap.parse_args()

    from live_service_pipeline import Pipeline
    root = B.REPO / "experiment_results" / "ispass_timing_slowdown" / a.stamp
    root.mkdir(parents=True, exist_ok=True)
    pipe = Pipeline(n_frames=a.frames)
    predict = a.workload == "full"
    cfg = dict(stamp=a.stamp, ns=a.ns, slowdowns=a.slowdowns, sim_seconds=a.sim_seconds,
               warm_sim_seconds=a.warm_sim_seconds, workload=a.workload, step_ms=STEP_MS,
               hardware=B.hardware(), started=time.strftime("%F %T"))
    json.dump(cfg, open(root / "config.json", "w"), indent=1)
    svc = B.LiveService(pipe, a.port)
    rows = []

    def simulated(tag, n):
        B.FRAME_MS = STEP_MS
        r = B.run_barrier(pipe, n, predict, STEP_MS, a.sim_seconds, a.warm_sim_seconds, True,
                          str(root / f"N{n}_simulated_{tag}.json"))
        row = dict(n=n, arm="simulated time", when=tag, slowdown=None, update_per_sim_s=r["update_hz"],
                   age_p50_sim_ms=r["age_p50"], age_p95_sim_ms=r["age_p95"], age_mean_sim_ms=r["age_mean"],
                   svc_mean_ms=r["svc_mean"], superseded=r["superseded"], raw=r)
        rows.append(row)
        print(f"{time.strftime('%T')} N={n:2d} simulated time ({tag:6s})            "
              f"updates per simulated s {row['update_per_sim_s']:5.1f} | age p50/p95 {row['age_p50_sim_ms']:4.0f}/{row['age_p95_sim_ms']:4.0f} ms | "
              f"service {row['svc_mean_ms']:5.1f} ms | superseded {100 * row['superseded']:4.1f}%", flush=True)

    for n in a.ns:
        simulated("before", n)
        for k in a.slowdowns:
            B.FRAME_MS = STEP_MS * k
            os.environ["LSB_FRAME_MS"] = repr(STEP_MS * k)        # the client and planner processes read it
            d = root / f"N{n}_wall_x{k:g}"
            live = svc.run_point(n, predict, a.sim_seconds * k, a.warm_sim_seconds * k, str(d))
            row = dict(n=n, arm="wall clock", slowdown=k, update_per_sim_s=live["update_hz"] * k,
                       age_p50_sim_ms=live["age_p50"] / k, age_p95_sim_ms=live["age_p95"] / k,
                       age_mean_sim_ms=live["age_mean"] / k, svc_mean_ms=live["svc_mean"],
                       superseded=live["superseded"], raw=live)
            rows.append(row)
            json.dump(rows, open(root / "results.json", "w"), indent=1)
            print(f"{time.strftime('%T')} N={n:2d} wall clock, {k:4g}x slower than real time "
                  f"updates per simulated s {row['update_per_sim_s']:5.1f} | age p50/p95 {row['age_p50_sim_ms']:4.0f}/{row['age_p95_sim_ms']:4.0f} ms | "
                  f"service {row['svc_mean_ms']:5.1f} ms | superseded {100 * row['superseded']:4.1f}%", flush=True)
        os.environ.pop("LSB_FRAME_MS", None)
        simulated("after", n)
        json.dump(rows, open(root / "results.json", "w"), indent=1)
    svc.server.stop(0)
    print("done", root / "results.json")


if __name__ == "__main__":
    main()
