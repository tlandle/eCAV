#!/usr/bin/env python3
"""Admission phase of the barrier model in the recordings of live_service_bench.py.

    python scripts/ispass/barrier_phase.py [--raw experiment_results/ispass_timing_live/live_20261111/raw] [--json out.json]

Inputs arrive every 50 ms. With a step of 25 ms the model can admit an input at the step of its capture or one
step later. Per workload, contributor count and step this script reports, over the repetitions:
  late        share of invocations admitted after the step of their capture
  overrun     share of invocations whose measured duration exceeds the input period
  switches    changes of the admission phase, and how many of them follow an overrun directly
  age         mean age at the planner (50 ms grid) and its error against the live service
  live admit  mean time from capture to admission in the live service
"""
import argparse
import glob
import json
import os
import re

import numpy as np

FRAME_MS = 50.0
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))


def barrier_age(j):
    """Planner sampling of run_barrier, replayed from the recorded invocations."""
    dt = j["dt_ms"]
    warm = j["warm_s"] * 1000.0
    total = (j["warm_s"] + j["duration_s"]) * 1000.0
    by_tick = {i["tick"]: i for i in j["invocations"]}
    ages, out, vis = [], [], None
    for m in range(int(round(total / dt))):
        t = m * dt
        if m in by_tick:
            out.append((by_tick[m]["deliver_tick"], by_tick[m]["seq"]))
        ready = [s for d, s in out if d <= m]
        if ready:
            vis = max(ready) if vis is None else max(vis, max(ready))
            out = [(d, s) for d, s in out if d > m]
        if abs(t / FRAME_MS - round(t / FRAME_MS)) < 1e-9 and t >= warm and vis is not None:
            ages.append(t - vis * FRAME_MS)
    return float(np.mean(ages))


def live_age(raw):
    t0, warm, dur = raw["t0_ns"], raw["warm_s"], raw["duration_s"]
    dl = sorted((d[3], d[0]) for d in raw["deliveries"])
    ages, j, best = [], 0, None
    for m in range(int(round(warm * 1000 / FRAME_MS)), int(round((warm + dur) * 1000 / FRAME_MS))):
        tp = t0 + int(m * FRAME_MS * 1e6)
        while j < len(dl) and dl[j][0] <= tp:
            best = dl[j][1] if best is None else max(best, dl[j][1])
            j += 1
        if best is not None:
            ages.append((tp - (t0 + int(best * FRAME_MS * 1e6))) / 1e6)
    return float(np.mean(ages))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--raw", default=os.path.join(ROOT, "experiment_results/ispass_timing_live/live_20261111/raw"))
    ap.add_argument("--json", default=None)
    a = ap.parse_args()
    cells = sorted({(m.group(1), int(m.group(2))) for d in glob.glob(os.path.join(a.raw, "*_N*_rep*"))
                    for m in [re.search(r"(\w+?)_N(\d+)_rep\d+$", d)] if m}, key=lambda c: (c[0], c[1]))
    rows = []
    for wl, n in cells:
        reps = sorted(glob.glob(os.path.join(a.raw, f"{wl}_N{n}_rep*")))
        live = [json.load(open(os.path.join(d, "live_raw.json"))) for d in reps]
        la = [live_age(x) for x in live]
        admit = [np.mean([(i["t_admit"] - (x["t0_ns"] + int(i["seq"] * FRAME_MS * 1e6))) / 1e6 for i in x["invocations"]]) for x in live]
        row = dict(workload=wl, n=n, reps=len(reps), live_age_ms=float(np.mean(la)), live_admit_ms=float(np.mean(admit)))
        for dt in (25, 50):
            late, over, sw, sw_over, err, svc = [], [], 0, 0, [], []
            for d, l in zip(reps, la):
                j = json.load(open(os.path.join(d, f"barrier_{dt}.json")))
                inv = [i for i in j["invocations"] if i["t_admit_ms"] >= j["warm_s"] * 1000.0]
                ph = [i["t_admit_ms"] - i["seq"] * FRAME_MS > 1e-6 for i in inv]
                c = [i["total_ms"] for i in inv]
                late.append(np.mean(ph)); over.append(np.mean([x > FRAME_MS for x in c])); svc.append(np.mean(c))
                for k in range(1, len(inv)):
                    if ph[k] != ph[k - 1]:
                        sw += 1
                        sw_over += c[k - 1] > FRAME_MS
                err.append(100.0 * (barrier_age(j) - l) / l)
            row[f"b{dt}"] = dict(service_ms=float(np.mean(svc)), late=float(np.mean(late)), overrun=float(np.mean(over)),
                                 switches=int(sw), switches_after_overrun=int(sw_over), age_err_pct=float(np.mean(err)))
        rows.append(row)
        b25, b50 = row["b25"], row["b50"]
        print("%-6s N %2d live age %6.1f ms admit %4.1f ms | 25 ms: service %5.1f late %4.1f%% overrun %4.1f%% switches %3d (%3d after an overrun) "
              "age %+5.1f%% | 50 ms: late %4.1f%% age %+5.1f%%" % (wl, n, row["live_age_ms"], row["live_admit_ms"], b25["service_ms"],
              100 * b25["late"], 100 * b25["overrun"], b25["switches"], b25["switches_after_overrun"], b25["age_err_pct"],
              100 * b50["late"], b50["age_err_pct"]))
    if a.json:
        json.dump(rows, open(a.json, "w"), indent=1)
        print("wrote", a.json)


if __name__ == "__main__":
    main()
