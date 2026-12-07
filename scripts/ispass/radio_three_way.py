#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""Three radio models on the same workload: live ns-3, the aggregate tables, and the receiver-specific traces.

    python scripts/ispass/radio_three_way.py --stamp rf_20261206 --held-out 3 4

Per sender count and payload the live reference is the recorded runs of the held-out seeds, which the data file of
the trace model does not contain (scripts/ispass/build_receiver_traces.py packs the other seeds). The aggregate
tables are sampled as the platform samples them (Ns3LutSampler, radio_fidelity_bench.run_table). The trace model is
played back as an edge manager plays it (Ns3TraceSampler). All three go through the reduction of
radio_fidelity_bench.py: per-message delay and delivery, and the age of state at the planner under the occupancy
gate with the recorded execution times of the full pipeline.

Per receiver the script also reports the downlink delivery ratio, the update rate at the planner, and the p95 age,
and how far the two models are from the live run receiver by receiver (same sender slot).

Output: paper_ispass/radio_three_way.json and radio_three_way.md."""
import argparse
import glob
import json
import math
import os
import re
import sys
import time

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, ROOT)
sys.path.insert(0, os.path.join(ROOT, "scripts/ispass"))

import radio_fidelity_bench as B                                                    # noqa: E402
from ecav.core.application.edge.latency.ns3_trace_sampler import Ns3TraceSampler, NONE  # noqa: E402
from ecav.core.application.edge.service_occupancy import ServiceOccupancy           # noqa: E402

RF = os.path.join(ROOT, "experiment_results/ispass_radio_fidelity")
DT = B.DT_MS


def durations(n):
    """Recorded execution times of the full pipeline. The recording has at most 30 contributors, so larger
    sender counts use the 30-contributor recording (as the bench does for 31)."""
    have = sorted(int(re.search(r"full_N(\d+)_rep", p).group(1)) for p in glob.glob(os.path.join(B.LIVE_TIMING, "full_N*_rep*")))
    nn = n if n in have else max(h for h in have if h <= n)
    out = []
    for p in sorted(glob.glob(os.path.join(B.LIVE_TIMING, f"full_N{nn}_rep*", "barrier_50.json"))):
        out += [float(i["total_ms"]) for i in json.load(open(p))["invocations"]]
    assert out, "no recorded execution times for %d contributors" % nn
    return out


def live_arm(stamp, n, p, s):
    z = np.load(os.path.join(RF, f"{stamp}_n{n}_p{p}_s{s}", "raw", f"N{n}_P{p}_s{s}_live.npz"))
    ul_ok, ul_ms = B.by_send_tick(z["ul_ok"], z["ul_ms"]); dl_ok, dl_ms = B.by_send_tick(z["dl_ok"], z["dl_ms"])
    return dict(ul_ok=ul_ok, ul_ms=ul_ms, dl_ok=dl_ok, dl_ms=dl_ms, wall_ms=z["wall_ms"])


def trace_arm(n, p, ticks, seed):
    """The recorded run and start step an edge manager with this seed would play back, for every sender slot."""
    t0 = time.perf_counter()
    sm = Ns3TraceSampler(n, p, seed=seed)
    idx = (sm.offset + np.arange(ticks)) % sm.steps_recorded
    out = {}
    for d, a in (("ul", sm._ul), ("dl", sm._dl)):
        raw = a[idx]
        ok, ms = B.by_send_tick(raw != NONE, np.where(raw != NONE, raw / 10.0, 0.0).astype(np.float32))
        out[d + "_ok"], out[d + "_ms"] = ok, ms
    out["wall_ms"] = np.full(ticks, (time.perf_counter() - t0) * 1000.0 / ticks, np.float32)
    return out, sm.entry, sm.run_seed


def per_receiver(arm, durs, ticks, warm=40):
    """Per receiver: downlink delivery ratio, updates per second at the planner, p95 and p99 age (the walk of
    radio_fidelity_bench.planner_age, kept per receiver)."""
    n = arm["ul_ok"].shape[1]
    warm = min(warm, ticks // 4)
    rows = []
    for u in range(n):
        gate = ServiceOccupancy(True, DT)
        arrive = {}
        for k in range(ticks):
            if arm["ul_ok"][k, u]:
                arrive.setdefault(int(math.ceil((k * DT + float(arm["ul_ms"][k, u])) / DT - 1e-9)), []).append(k)
        deliver, di = {}, 0
        for m in range(ticks):
            f = gate.admit(m, [(s, None) for s in sorted(arrive.get(m, []))])
            if f is None:
                continue
            c = durs[di % len(durs)]; di += 1
            gate.occupy(m, c)
            md = m + int(math.ceil(c / DT - 1e-9))
            if md >= ticks or not arm["dl_ok"][md, u]:
                continue
            mv = int(math.ceil((md * DT + float(arm["dl_ms"][md, u])) / DT - 1e-9))
            if mv < ticks:
                deliver[mv] = max(deliver.get(mv, -1), f[0])
        cur, updates, ages = -1, 0, []
        for m in range(ticks):
            if m in deliver and deliver[m] > cur:
                cur = deliver[m]
                updates += m >= warm
            if m >= warm and cur >= 0:
                ages.append((m - cur) * DT)
        ages = np.array(ages)
        rows.append(dict(delivery=float(arm["dl_ok"][:, u].mean()), rate=updates / ((ticks - warm) * DT / 1000.0),
                         age_p95=float(np.percentile(ages, 95)) if ages.size else float("nan"),
                         age_p99=float(np.percentile(ages, 99)) if ages.size else float("nan")))
    return rows


def against_live(rows, live):
    """Receiver-by-receiver distance of a model from the live run (same sender slot)."""
    dd = [abs(a["delivery"] - b["delivery"]) for a, b in zip(rows, live)]
    dr = [abs(a["rate"] - b["rate"]) for a, b in zip(rows, live)]
    da = [abs(a["age_p95"] - b["age_p95"]) for a, b in zip(rows, live) if not (math.isnan(a["age_p95"]) or math.isnan(b["age_p95"]))]
    served = sum(1 for a, b in zip(rows, live) if math.isnan(a["age_p95"]) != math.isnan(b["age_p95"]))
    return dict(recv_delivery_mae=float(np.mean(dd)), recv_delivery_max=float(max(dd)), recv_rate_mae=float(np.mean(dr)),
                recv_age_p95_mae=float(np.mean(da)) if da else float("nan"), recv_served_mismatch=int(served))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--stamp", required=True)
    ap.add_argument("--held-out", type=int, nargs="+", required=True)
    ap.add_argument("--ns", type=int, nargs="*", default=None)
    ap.add_argument("--payloads", type=int, nargs="*", default=None)
    a = ap.parse_args()
    cells = sorted({tuple(int(x) for x in re.search(r"_n(\d+)_p(\d+)_s\d+$", d).groups())
                    for d in glob.glob(os.path.join(RF, a.stamp + "_n*_p*_s*")) if glob.glob(os.path.join(d, "raw", "*_live.npz"))},
                   key=lambda c: (c[1], c[0]))
    rows = []
    for n, p in cells:
        if (a.ns and n not in a.ns) or (a.payloads and p not in a.payloads):
            continue
        durs = durations(n)
        acc = {}
        for s in a.held_out:
            live = live_arm(a.stamp, n, p, s)
            T = live["ul_ok"].shape[0]
            tr, entry, run = trace_arm(n, p, T, s)
            arms = {"live": live, "table": B.run_table(n, p, T, s), "traces": tr}
            pr = {k: per_receiver(v, durs, T) for k, v in arms.items()}
            for name, arm in arms.items():
                r = B.summarize(arm, durs, T)
                r["update_rate"] = float(np.mean([x["rate"] for x in pr[name]]))
                r["receivers_full"] = sum(x["delivery"] > 0.99 for x in pr[name])
                r["receivers_none"] = sum(x["delivery"] < 0.01 for x in pr[name])
                if name != "live":
                    r.update(against_live(pr[name], pr["live"]))
                acc.setdefault(name, []).append(r)
        for name, rs in acc.items():
            row = {k: float(np.nanmean([r[k] for r in rs])) for k in rs[0] if isinstance(rs[0][k], (int, float))}
            row.update(model=name, n=n, payload=p, seeds=a.held_out, ticks=T)
            if name == "traces":
                row["entry"] = list(entry)
            rows.append(row)
            print("N %3d P %5d %-6s DL p50/p95 %6.1f/%6.1f del %.2f | rate %5.2f /s | age p50/p95/p99 %5.0f/%5.0f/%5.0f cover %.2f | full/none %4.1f/%4.1f%s"
                  % (n, p, name, row["dl_p50"], row["dl_p95"], row["dl_delivery"], row["update_rate"], row["age_p50"], row["age_p95"],
                     row["age_p99"], row["coverage"], row["receivers_full"], row["receivers_none"],
                     "" if name == "live" else " | per receiver: delivery %.3f, rate %.2f /s, p95 age %.0f ms, served mismatch %.1f"
                     % (row["recv_delivery_mae"], row["recv_rate_mae"], row["recv_age_p95_mae"], row["recv_served_mismatch"])), flush=True)
    out = os.path.join(ROOT, "paper_ispass")
    json.dump(rows, open(os.path.join(out, "radio_three_way.json"), "w"), indent=1)
    with open(os.path.join(out, "radio_three_way.md"), "w") as f:
        f.write("| N | payload | model | DL p50/p95 (ms) | DL del. | updates/s | age p50/p95/p99 (ms) | coverage | receivers full/none | per-receiver delivery error | per-receiver p95 age error (ms) | wall ms / step |\n|---|---|---|---|---|---|---|---|---|---|---|---|\n")
        for r in rows:
            f.write("| %d | %d | %s | %.1f/%.1f | %.2f | %.2f | %.0f/%.0f/%.0f | %.2f | %.1f/%.1f | %s | %s | %.3f |\n"
                    % (r["n"], r["payload"], r["model"], r["dl_p50"], r["dl_p95"], r["dl_delivery"], r["update_rate"], r["age_p50"], r["age_p95"],
                       r["age_p99"], r["coverage"], r["receivers_full"], r["receivers_none"],
                       "" if r["model"] == "live" else "%.3f" % r["recv_delivery_mae"],
                       "" if r["model"] == "live" else "%.0f" % r["recv_age_p95_mae"], r["wall_ms_per_tick"]))
    print("wrote", os.path.join(out, "radio_three_way.json"))


if __name__ == "__main__":
    main()
