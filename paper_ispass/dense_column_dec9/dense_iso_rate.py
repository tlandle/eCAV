#!/usr/bin/env python3
"""dense_rate_split.py <experiment_results>: messages of the edge that the two lane leads consume in the first encounter
(launch of car 0 to its contact or clearing): distinct publish ticks per second over all tracks, distinct generation
ticks per second, age at use over all tracks. Sharing arms only."""
import csv, glob, os, statistics as st, sys
ROOT = sys.argv[1]
ARMS = [("scp_dense", "ispass_dnja_onboard", "idealized sharing"), ("scp_denseti", "ispass_dnjti_onboard", "timed sharing"),
        ("scp_denseci", "ispass_dnjci_onboard", "computation only"), ("scp_denser", "ispass_dnjr_onboard", "radio only")]
med = lambda v: st.median(v) if v else float("nan")
for n in (8, 16):
    for root, stamp, name in ARMS:
        pub, gen, age, agec, ticks_any = [], [], [], [], []
        for f in sorted(glob.glob(f"{ROOT}/{root}/{stamp}_n{n}/**/run_*/evaluation_output/per_tick_age.csv", recursive=True)):
            ev = os.path.dirname(f)
            cs = list(csv.DictReader(open(ev + "/cross_stream.csv")))
            la = [int(r["step"]) for r in cs if r["car"] == "0" and r["event"] == "launched"]
            if not la: continue
            t0 = la[0]
            end = min([int(r["step"]) for r in cs if r["car"] == "0" and (r["event"].startswith("contact") or r["event"] == "cleared") and int(r["step"]) > t0] + [t0 + 80])
            ids = {}
            for r in csv.DictReader(open(ev + "/column_trace.csv")):
                if r["step"] != "0": break
                ids[int(r["index"])] = r["actor_id"]
            leads = {ids[0], ids[n // 2]}
            P = {k: set() for k in leads}; G = {k: set() for k in leads}; A = {k: [] for k in leads}; AC = {k: [] for k in leads}; T = {k: set() for k in leads}
            with open(f) as fh:
                next(fh)
                for line in fh:
                    p = line.split(",", 4)
                    if p[3] not in leads: continue
                    t = int(p[0])
                    if t < t0 or t > end: continue
                    c = line.split(",")
                    if c[6] != "edge": continue
                    P[p[3]].add(c[9]); G[p[3]].add(c[8]); T[p[3]].add(t)
                    if c[12]:
                        A[p[3]].append(float(c[12]))
                        if c[21] == "1": AC[p[3]].append(float(c[12]))
            w = end - t0 + 1
            for k in leads:
                pub.append(20.0 * len(P[k]) / w); gen.append(20.0 * len(G[k]) / w); ticks_any.append(100.0 * len(T[k]) / w)
                if A[k]: age.append(st.median(A[k]))
                if AC[k]: agec.append(sorted(AC[k])[int(0.99 * (len(AC[k]) - 1))])
        print(f"{n:2d} vehicles, {name:18s}: ticks with any edge state {med(ticks_any):5.1f}% | distinct publish ticks/s {med(pub):4.1f} | distinct generation ticks/s {med(gen):4.1f} | "
              f"age at use, all tracks, median {med(age):4.0f} ms | car's state p99 age (median over leads) {med(agec):4.0f} ms | leads {len(pub)}")
