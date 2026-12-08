#!/usr/bin/env python3
"""Where a tick of a launch_scale.sh run goes: stages on the critical path and resources.

    python scripts/ispass/scale_profile.py <run dir> [<run dir> ...] [--skip 5] [--json out.json]

The tick ends when the last vehicle client has reported, so the critical path of a tick runs through that client.
Per tick the script takes the client that reports last and splits the tick wall time (orchestrator log) into

    world tick         CARLA world.tick() in the orchestrator
    frame wait         that client waits until the five sensor frames of the tick have arrived ([SENSOR SYNC])
    inference call     JPEG encoding, round trip to the shared detection service, parsing ([ML Manager])
    perception rest    detection outside the two rows above: LiDAR placement, fusion, tracking
    planning, control  run_step of the client
    edge step          step of the edge process that reports last in the tick ([EDGE TICK] edge_step, t_reported)
    messaging, rest    tick wall minus the rows above (orchestrator, edge fan-out, replies, queueing)

It also reports, over all clients, the mean of each client stage (how long the other clients are done before the
last one), the handler time of the detection service against the round trip seen by the clients, and from the
memory log of the run (logs/<tag>_mem.log or <run dir>/../../logs) the peak GPU memory and the mean GPU utilisation
of the rendering GPUs, and the peak host memory.
"""
import glob
import json
import os
import re
import statistics as st
import sys

F = r"([-\d.]+)"
TIM = re.compile(rf"\[CLIENT TIMING VEHICLE (\d+) TICK (\d+)\] t_recv={F} t_start={F} t_built={F} t_sent={F}")
TICK = re.compile(rf"\[CLIENT VEHICLE TICK (\d+)\] update_info={F}ms \| run_step={F}ms")
ML = re.compile(rf"\[ML Manager\] serialize={F}ms rpc={F}ms parse={F}ms")
UPD = re.compile(rf"\[VehicleManager update_info\] localize={F}ms \| detect={F}ms")
SYNC = re.compile(rf"\[SENSOR SYNC\] id=\S+ tick=\S+ frame=(\d+) wait_ms={F}")
SRV = re.compile(rf"\[PerceptionServicer\].*?decode={F}ms inference={F}ms encode={F}ms total={F}ms")
ORCH = re.compile(r"\[SCALE_TOWN06\] tick (\d+) wall=(\d+)ms clients=(\d+)ms world=(\d+)ms")
EDGE = re.compile(rf"\[EDGE TICK (\d+)\].*?edge_step={F}ms.*?t_reported={F}")


def mean(v):
    return st.mean(v) if v else float("nan")


def clients(d):
    """{vehicle: {tick: stages}} from the client logs."""
    out = {}
    for f in glob.glob(os.path.join(d, "*", "veh_*.log")):
        cur, ticks = {}, {}
        for line in open(f, errors="replace"):
            if "[" not in line:
                continue
            m = SYNC.search(line)
            if m:
                cur["wait"] = max(cur.get("wait", 0.0), float(m.group(2))); continue
            m = ML.search(line)
            if m:
                cur["call"] = float(m.group(1)) + float(m.group(2)) + float(m.group(3)); cur["rpc"] = float(m.group(2)); continue
            m = UPD.search(line)
            if m:
                cur["detect"] = float(m.group(2)); continue
            m = TICK.search(line)
            if m:
                cur.update(n=int(m.group(1)), update_info=float(m.group(2)), run_step=float(m.group(3))); continue
            m = TIM.search(line)
            if m:
                cur.update(t_recv=float(m.group(3)), t_start=float(m.group(4)), t_built=float(m.group(5)), t_sent=float(m.group(6)))
                if "n" in cur:
                    ticks[cur["n"]] = cur
                cur = {}
        if ticks:
            out[os.path.basename(f)] = ticks
    return out


def profile(d, skip):
    d = d.rstrip("/")
    tag = os.path.basename(d)
    orch = {}
    for f in glob.glob(os.path.join(d, "*", "orch.log")):
        for m in ORCH.finditer(open(f, errors="replace").read()):
            orch[int(m.group(1))] = (float(m.group(2)), float(m.group(3)), float(m.group(4)))
    edge = {}
    for f in glob.glob(os.path.join(d, "*", "edge*.log")):
        for m in EDGE.finditer(re.sub(r"\x1b\[[0-9;]*m", "", open(f, errors="replace").read())):
            edge.setdefault(int(m.group(1)), []).append((float(m.group(3)), float(m.group(2))))
    cl = clients(d)
    rows = {k: [] for k in ("wall", "world", "wait", "call", "perc_rest", "plan", "edge", "rest")}
    allc = {k: [] for k in ("wait", "call", "perc_rest", "plan", "compute")}
    for n in sorted(orch):
        if n <= skip:
            continue
        cand = [t[n] for t in cl.values() if n in t]
        if not cand:
            continue
        last = max(cand, key=lambda c: c["t_sent"])
        wall, _, world = orch[n]
        wait = last.get("wait", 0.0); call = last.get("call", 0.0)
        perc_rest = max(0.0, last.get("detect", 0.0) - wait - call) + max(0.0, last["update_info"] - last.get("detect", last["update_info"]))
        plan = last["run_step"]
        e = max(edge.get(n, [(0.0, 0.0)]))[1]
        rest = wall - world - wait - call - perc_rest - plan - e
        for k, v in zip(rows, (wall, world, wait, call, perc_rest, plan, e, rest)):
            rows[k].append(v)
        for c in cand:
            w = c.get("wait", 0.0); ca = c.get("call", 0.0)
            allc["wait"].append(w); allc["call"].append(ca)
            allc["perc_rest"].append(max(0.0, c.get("detect", 0.0) - w - ca)); allc["plan"].append(c["run_step"])
            allc["compute"].append((c["t_sent"] - c["t_start"]) * 1000.0)
    srv = []
    for f in glob.glob(os.path.join(d, "yolo_grpc*.log")):
        if os.path.basename(f) == "yolo_grpc.log" and glob.glob(os.path.join(d, "yolo_grpc_r*.log")):
            continue
        srv += [float(m.group(4)) for m in SRV.finditer(open(f, errors="replace").read())]
    rpc = [c["rpc"] for t in cl.values() for n, c in t.items() if n > skip and "rpc" in c]
    r = dict(tag=tag, vehicles=len(cl), ticks=len(rows["wall"]),
             critical={k: mean(v) for k, v in rows.items()}, all_clients={k: mean(v) for k, v in allc.items()},
             service_handler_ms=mean(srv), client_rpc_ms=mean(rpc))
    mem = None
    for cand in (os.path.join(d, "gpu_mem.log"), os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(d))), "logs", tag + "_mem.log")):
        if os.path.exists(cand):
            mem = cand; break
    if mem:
        gm, gu, hosts = [], [], {}
        for line in open(mem, errors="replace"):
            m = re.search(r"gpu MiB ([\d ]+) util ([\d ]+) load", line)
            if not m:
                continue
            a = [int(x) for x in m.group(1).split()]; u = [int(x) for x in m.group(2).split()]
            gm.append(a); gu.append(u)
            for name, used in re.findall(r"(host|c3|c4|orch) (\d+) of \d+ GiB", line):
                hosts[name] = max(hosts.get(name, 0), int(used))
        if gm:
            peak = [max(x[i] for x in gm) for i in range(len(gm[0]))]
            busy = [x for x, y in zip(gu, gm) if max(y[:4]) > 0.8 * max(peak[:4])]      # samples with the sensors spawned
            r.update(gpu_peak_mib=peak, render_gpu_util_mean=mean([mean(x[:4]) for x in busy]) if busy else float("nan"),
                     render_gpu_util_max=max((max(x[:4]) for x in busy), default=float("nan")), host_peak_gib=hosts)
    return r


def main():
    args = sys.argv[1:]
    skip, out = 5, None
    if "--skip" in args:
        i = args.index("--skip"); skip = int(args[i + 1]); del args[i:i + 2]
    if "--json" in args:
        i = args.index("--json"); out = args[i + 1]; del args[i:i + 2]
    res = []
    for d in args:
        r = profile(d, skip); res.append(r)
        c, a = r["critical"], r["all_clients"]
        w = c["wall"]
        print("%s: %d vehicle clients, %d ticks, tick %.0f ms" % (r["tag"], r["vehicles"], r["ticks"], w))
        for k, lab in (("world", "world tick"), ("wait", "frame wait"), ("call", "inference call"), ("perc_rest", "perception rest"),
                       ("plan", "planning, control"), ("edge", "edge step"), ("rest", "messaging, rest")):
            print("    %-18s %8.0f ms %5.1f %%" % (lab, c[k], 100.0 * c[k] / w if w == w and w else float("nan")))
        print("    all clients: frame wait %.0f ms, inference call %.0f ms, perception rest %.0f ms, planning %.0f ms, client step %.0f ms"
              % (a["wait"], a["call"], a["perc_rest"], a["plan"], a["compute"]))
        print("    detection service: handler %.0f ms, round trip at the clients %.0f ms" % (r["service_handler_ms"], r["client_rpc_ms"]))
        if "gpu_peak_mib" in r:
            print("    GPU peak MiB %s, rendering GPUs utilisation mean %.0f %% max %.0f %%, host peak GiB %s"
                  % (r["gpu_peak_mib"], r["render_gpu_util_mean"], r["render_gpu_util_max"], r["host_peak_gib"]))
    if out:
        json.dump(res, open(out, "w"), indent=1)
        print("wrote", out)


if __name__ == "__main__":
    main()
