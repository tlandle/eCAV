#!/usr/bin/env python
"""Per run of a scale series with radio and edge delays: tick time, edge admission, publication rate of the edges,
and delivery per receiving vehicle.

    python scripts/ispass/scale_series_report.py <ticks> <run dir> [<run dir> ...] [--json out.json]

Tick time: [SCALE_TOWN06] tick lines of the orchestrator, ticks 6..<ticks>.
Per edge process (last [EDGE_METRICS] lines of edge*.log): service_occupancy (offered, admitted), composed_delay
(measured execution time, uplink delay), radio_model (downlink messages sent, lost, delivered, superseded, receivers
and receivers without any delivered message). A publication is one admitted result sent to every vehicle of the
edge, so publications = dl_sent / receivers. Rates are per simulated second (dt 50 ms)."""
import ast
import glob
import json
import os
import re
import sys

import numpy as np

DT = 0.05
args = sys.argv[1:]
out = None
if "--json" in args:
    i = args.index("--json"); out = args[i + 1]; del args[i:i + 2]
tmax = int(args[0])
rows = []
for d in args[1:]:
    d = d.rstrip("/")
    tag = os.path.basename(d)
    orch = glob.glob(f"{d}/*/orch.log")
    wall = np.array([float(w) for t, w in re.findall(r"\[SCALE_TOWN06\] tick (\d+) wall=(\d+)ms",
                                                     open(orch[0], errors="replace").read()) if 5 < int(t) <= tmax]) if orch else np.array([])
    edges = []
    for f in sorted(glob.glob(f"{d}/*/edge*.log")):
        s = re.sub(r"\x1b\[[0-9;]*m", "", open(f, errors="replace").read())
        m = {}
        for key in ("service_occupancy", "composed_delay", "radio_model"):
            hits = re.findall(r"EDGE_METRICS\] %s=(\{.*\})" % key, s)
            if hits:
                m[key] = ast.literal_eval(hits[-1])
        if m:
            edges.append(m)
    r = dict(tag=tag, ticks=int(wall.size), edges=len(edges), traceback=0)
    for f in glob.glob(f"{d}/*/*.log"):
        r["traceback"] += open(f, errors="replace").read().count("Traceback")
    if wall.size:
        r.update(tick_mean=float(wall.mean()), tick_std=float(wall.std(ddof=1)), tick_p50=float(np.percentile(wall, 50)),
                 tick_p99=float(np.percentile(wall, 99)))
    so = [e["service_occupancy"] for e in edges if "service_occupancy" in e]
    cd = [e["composed_delay"] for e in edges if "composed_delay" in e]
    rm = [e["radio_model"] for e in edges if "radio_model" in e]
    sim_s = tmax * DT
    if so:
        r.update(offered=sum(x["offered"] for x in so), admitted=sum(x["admitted"] for x in so),
                 admitted_fraction=sum(x["admitted"] for x in so) / max(1, sum(x["offered"] for x in so)),
                 admitted_per_s=float(np.mean([x["admitted"] for x in so])) / sim_s)
    if cd:
        r.update(compute_ms_mean=float(np.mean([x["compute_ms_mean"] for x in cd])),
                 compute_ms_max=float(max(x["compute_ms_mean"] for x in cd)),
                 ul_ms_mean=float(np.mean([x["ul_ms_mean"] for x in cd])),
                 dl_stamp_ms_mean=float(np.mean([x["dl_ms_mean"] for x in cd])),
                 superseded_in_transit=sum(x.get("frames_superseded_in_transit", 0) for x in cd))
    tr = [x for x in rm if x.get("model") == "traces"]
    if tr:
        recv = sum(x["receivers"] for x in tr)
        r.update(radio="traces", receivers=recv, receivers_none=sum(x["receivers_none"] for x in tr),
                 receivers_all=sum(x["receivers_all"] for x in tr),
                 dl_sent=sum(x["dl_sent"] for x in tr), dl_lost=sum(x["dl_lost"] for x in tr),
                 dl_delivered=sum(x["dl_delivered"] for x in tr), dl_superseded=sum(x["dl_superseded"] for x in tr),
                 publications_per_s=float(np.mean([x["dl_sent"] / max(1, x["receivers"]) for x in tr])) / sim_s,
                 delivered_per_receiver_s=sum(x["dl_delivered"] for x in tr) / max(1, recv) / sim_s,
                 entries=sorted({k for x in tr for k in x.get("entries", {})}),
                 none_per_edge=[x["receivers_none"] for x in tr], recv_per_edge=[x["receivers"] for x in tr],
                 dl_ms_mean=float(np.nanmean([x["dl_ms_mean"] for x in tr])), dl_ms_p95=float(np.nanmax([x["dl_ms_p95"] for x in tr])))
        served = recv - r["receivers_none"]
        r["delivered_per_served_receiver_s"] = r["dl_delivered"] / max(1, served) / sim_s
        r["fraction_none"] = r["receivers_none"] / max(1, recv)
    elif rm:
        r["radio"] = str(rm[0].get("model"))
    rows.append(r)
    print(f"{tag}: ticks {r['ticks']}, edges {r['edges']}, Traceback {r['traceback']}"
          + (f", tick mean {r['tick_mean']:.1f} ms std {r['tick_std']:.1f} p50 {r['tick_p50']:.1f} p99 {r['tick_p99']:.1f}" if wall.size else ""))
    if so:
        print(f"    edge: offered {r['offered']}, admitted {r['admitted']} ({100 * r['admitted_fraction']:.1f}%), "
              f"{r['admitted_per_s']:.1f} admitted per s and edge"
              + (f", execution {r['compute_ms_mean']:.0f} ms mean (max edge {r['compute_ms_max']:.0f}), uplink {r['ul_ms_mean']:.0f} ms, "
                 f"superseded in transit {r['superseded_in_transit']}" if cd else ""))
    if tr:
        print(f"    radio traces {r['entries']}: {r['publications_per_s']:.1f} publications per s and edge, receivers {r['receivers']}, "
              f"without any {r['receivers_none']} ({100 * r['fraction_none']:.1f}%), with all {r['receivers_all']}, "
              f"sent {r['dl_sent']} lost {r['dl_lost']} delivered {r['dl_delivered']} superseded {r['dl_superseded']}, "
              f"delivered per receiver {r['delivered_per_receiver_s']:.2f}/s (served receivers {r['delivered_per_served_receiver_s']:.2f}/s), "
              f"downlink {r['dl_ms_mean']:.0f} ms mean, p95 max {r['dl_ms_p95']:.0f}")
        print(f"    per edge without any: {r['none_per_edge']} of {r['recv_per_edge']}")
if out:
    json.dump(rows, open(out, "w"), indent=1)
    print("wrote", out)
