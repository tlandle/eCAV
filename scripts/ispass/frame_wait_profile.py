#!/usr/bin/env python3
"""What bounds the sensor frame wait of a perception run (launch_scale.sh with ECAV_SENSOR_TIMING=1 and the host
samplers of the profile chain).

    python scripts/ispass/frame_wait_profile.py <run dir> [<run dir> ...] [--skip 5] [--json out.json]

Frame arrival. Every client logs the wall-clock arrival of each sensor frame ([SENSOR RX] with the simulator frame
number). Per simulation step the script takes all frames of that step over all clients and reports, relative
to the first arrival of the step: when half and when all frames have arrived, the frames and megabytes per second
between the first and the last arrival, and per client the spread of its own five frames (a client's frames arriving
together while clients are served one after another points at the rendering servers working through the vehicles).
Hosts. From <run dir>/prof/{sim,orch,client_a,client_b}.log (one line per second: /proc/stat, network byte counters,
GPU utilisation and memory per GPU; every 5 s the busiest threads): CPU busy share, network MB/s sent by the simulator
host and received by the client hosts, utilisation of the rendering GPUs, and the CPU share of the busiest threads
of the simulator processes, all over the measured ticks.
"""
import glob
import json
import os
import re
import statistics as st
import sys

F = r"([-\d.]+)"
RX = re.compile(rf"\[SENSOR RX\] kind=(\w+) sensor=(\d+) frame=(\d+) sim_t={F} t={F} bytes=(\d+)")
TIM = re.compile(rf"\[CLIENT TIMING VEHICLE (\d+) TICK (\d+)\] t_recv={F} t_start={F} t_built={F} t_sent={F}")
SAMP = re.compile(r"^S ([\d.]+) \| cpu +([\d ]+) \| net (.*?)\| memavail_kb (\d+) \| gpu (.*)$")
SRV = re.compile(r"^V ([\d.]+) \|(.*)$")
THR = re.compile(r"^T ([\d.]+) \|\s+(\d+)\s+\S+\s+\S+\s+\S+\s+\S+\s+\S+\s+\S+\s+\S\s+([\d.]+)\s+[\d.]+\s+\S+\s+(.+?)\s*$")


def mean(v):
    return st.mean(v) if v else float("nan")


def arrivals(d, skip):
    by_step = {}                 # simulator frame -> [(t, kind, bytes, client)]
    span = [float("inf"), 0.0]   # wall-clock window of the measured ticks
    nveh = 0
    for f in glob.glob(os.path.join(d, "*", "veh_*.log")):
        nveh += 1
        for line in open(f, errors="replace"):
            if "[SENSOR RX]" in line:
                m = RX.search(line)
                if m:
                    by_step.setdefault(int(m.group(3)), []).append((float(m.group(5)), m.group(1), int(m.group(6)), f))   # by simulator frame number
            elif "[CLIENT TIMING" in line:
                m = TIM.search(line)
                if m and int(m.group(2)) > skip:
                    span[0] = min(span[0], float(m.group(3))); span[1] = max(span[1], float(m.group(6)))
    steps = sorted(k for k, v in by_step.items() if span[0] <= min(x[0] for x in v) <= span[1])
    half, full, fps, mbps, own, cams, lid, c50, c90, lin = [], [], [], [], [], [], [], [], [], []
    for k in steps:
        v = sorted(by_step[k]); t0 = v[0][0]; t1 = v[-1][0]
        if t1 <= t0:
            continue
        half.append((v[len(v) // 2][0] - t0) * 1000); full.append((t1 - t0) * 1000)
        fps.append(len(v) / (t1 - t0)); mbps.append(sum(x[2] for x in v) / 1e6 / (t1 - t0))
        per = {}
        for t, kind, b, c in v:
            per.setdefault(c, []).append(t)
        own.append(mean([(max(x) - min(x)) * 1000 for x in per.values() if len(x) > 1]))
        done = sorted((max(x) - t0) * 1000 for x in per.values())          # when each client has its frames
        c50.append(done[len(done) // 2]); c90.append(done[int(0.9 * (len(done) - 1))])
        if len(done) > 2 and done[-1] > 0:                                   # 1.0: clients complete at a steady rate
            n = len(done); mx = (n - 1) / 2.0; my = sum(done) / n
            sxy = sum((i - mx) * (d - my) for i, d in enumerate(done)); sxx = sum((i - mx) ** 2 for i in range(n)); syy = sum((d - my) ** 2 for d in done)
            lin.append(sxy * sxy / (sxx * syy) if sxx and syy else float('nan'))
        cams.append(sum(1 for x in v if x[1] == "camera")); lid.append(sum(1 for x in v if x[1] == "lidar"))
    return dict(vehicles=nveh, steps=len(half), frames_per_step=mean([a + b for a, b in zip(cams, lid)]), half_ms=mean(half), all_ms=mean(full),
                frames_per_s=mean(fps), mb_per_s=mean(mbps), own_spread_ms=mean(own), client_done_p50_ms=mean(c50), client_done_p90_ms=mean(c90),
                client_done_linearity=mean(lin), window=span)


def host(path, window):
    rows, thr, srv = [], {}, {}
    if not os.path.exists(path):
        return None
    for line in open(path, errors="replace"):
        m = SAMP.match(line)
        if m:
            t = float(m.group(1))
            if window[0] <= t <= window[1]:
                cpu = [int(x) for x in m.group(2).split()]
                gpu = [tuple(int(y) for y in x.split(",")) for x in m.group(5).split(";") if "," in x]
                net = m.group(3).split()
                if net and ':' in net[0]:                      # second sampler: iface:rx,tx per interface, the busiest interface counts
                    pairs = [tuple(int(v) for v in x.split(':', 1)[1].split(',')) for x in net if ':' in x and ',' in x]
                    rx = max((a for a, _ in pairs), default=0); tx = max((b for _, b in pairs), default=0)
                else:
                    rx, tx = int(net[0]), int(net[1])
                rows.append((t, cpu, rx, tx, int(m.group(4)), gpu))
            continue
        m = SRV.match(line)
        if m:
            if window[0] <= float(m.group(1)) <= window[1]:
                for x in m.group(2).split():
                    port, w, c = x.split(':')
                    if w and c:
                        srv.setdefault(port, []).append((float(m.group(1)), int(w), int(c)))
            continue
        m = THR.match(line)
        if m and window[0] <= float(m.group(1)) <= window[1]:
            thr.setdefault((m.group(4), m.group(2)), []).append(float(m.group(3)))
    if len(rows) < 2:
        return None
    a, b = rows[0], rows[-1]
    dt = b[0] - a[0]
    tot = sum(b[1]) - sum(a[1]); idle = (b[1][3] + b[1][4]) - (a[1][3] + a[1][4])
    r = dict(samples=len(rows), cpu_busy=1.0 - idle / tot if tot else float("nan"), rx_mb_s=(b[2] - a[2]) / 1e6 / dt, tx_mb_s=(b[3] - a[3]) / 1e6 / dt,
             mem_used_min_avail_gib=min(x[4] for x in rows) / 1048576.0)
    if rows[0][5]:
        n = len(rows[0][5])
        r["gpu_util_mean"] = [round(mean([x[5][i][0] for x in rows if len(x[5]) == n]), 1) for i in range(n)]
        r["gpu_util_p95"] = [sorted(x[5][i][0] for x in rows if len(x[5]) == n)[int(0.95 * (len(rows) - 1))] for i in range(n)]
        r["gpu_mem_max_mib"] = [max(x[5][i][1] for x in rows if len(x[5]) == n) for i in range(n)]
    nsamp = max((len(v) for v in thr.values()), default=1)
    top = sorted(((sum(v) / nsamp, k[0], len(v)) for k, v in thr.items()), reverse=True)[:12]
    byname = {}
    for (name, tid), v in thr.items():
        byname.setdefault(name, []).append(sum(v) / nsamp)
    if srv:      # per simulator process: MB/s written and CPU cores used (100 clock ticks per second)
        r["servers"] = {p: (round((v[-1][1] - v[0][1]) / 1e6 / max(1e-9, v[-1][0] - v[0][0]), 1), round((v[-1][2] - v[0][2]) / 100.0 / max(1e-9, v[-1][0] - v[0][0]), 2)) for p, v in sorted(srv.items()) if len(v) > 1}
    r["threads_top"] = [(name, round(c, 1)) for c, name, _ in top]
    r["thread_groups"] = {k: (len(v), round(max(v), 1), round(sum(v), 1)) for k, v in sorted(byname.items(), key=lambda kv: -sum(kv[1]))[:8]}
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
        d = d.rstrip("/")
        a = arrivals(d, skip)
        r = dict(tag=os.path.basename(d), arrival=a, hosts={k: host(os.path.join(d, "prof", k + ".log"), a["window"]) for k in ("sim", "orch", "client_a", "client_b")})
        res.append(r)
        print("%s: %d clients, %d steps, %.0f frames per step" % (r["tag"], a["vehicles"], a["steps"], a["frames_per_step"]))
        print("    frames of a step: half after %.0f ms, all after %.0f ms from the first; %.0f frames/s, %.0f MB/s; a client's own five frames within %.0f ms"
              % (a["half_ms"], a["all_ms"], a["frames_per_s"], a["mb_per_s"], a["own_spread_ms"]))
        print("    clients complete: half after %.0f ms, 90%% after %.0f ms, all after %.0f ms; linearity of the completion order %.3f"
              % (a["client_done_p50_ms"], a["client_done_p90_ms"], a["all_ms"], a["client_done_linearity"]))
        for k, h in r["hosts"].items():
            if not h:
                continue
            g = (" | GPU util mean %s p95 %s, memory max MiB %s" % (h["gpu_util_mean"], h["gpu_util_p95"], h["gpu_mem_max_mib"])) if "gpu_util_mean" in h else ""
            print("    %-8s CPU busy %4.1f %%, sent %6.1f MB/s, received %6.1f MB/s%s" % (k, 100 * h["cpu_busy"], h["tx_mb_s"], h["rx_mb_s"], g))
            if k == "sim":
                print("             thread groups (count, busiest %%CPU, sum %%CPU): %s" % h["thread_groups"])
                if "servers" in h:
                    print("             simulator processes by port (MB/s written, cores): %s" % h["servers"])
    if out:
        json.dump(res, open(out, "w"), indent=1)
        print("wrote", out)


if __name__ == "__main__":
    main()
