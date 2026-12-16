#!/usr/bin/env python3
"""dense_split_runs.py <experiment_results> <n> : per run of the timed arm and of the computation arm: mean and p95 of
the charged execution time, share of frames superseded, admissions inside the first-encounter window, and the share of
window ticks in which the two lane leads hold a forecast for car 0 (mean of the two leads)."""
import csv, glob, json, os, statistics as st, sys
ROOT, n = sys.argv[1], int(sys.argv[2])
ARMS = [("scp_denseta", "ispass_dnjta_onboard", "all terms"), ("scp_denseca", "ispass_dnjca_onboard", "exec+occ")]


def find(d, key, out):
    if isinstance(d, dict):
        for k, x in d.items():
            if k == key: out.append(x)
            else: find(x, key, out)
    elif isinstance(d, list):
        for x in d: find(x, key, out)
    return out


rows = []
for root, stamp, name in ARMS:
    for f in sorted(glob.glob(f"{ROOT}/{root}/{stamp}_n{n}/**/run_*/evaluation_output/per_tick_age.csv", recursive=True)):
        ev = os.path.dirname(f); rd = os.path.dirname(ev)
        m = json.load(open(rd + "/simulation_metrics.json"))
        c = find(m, "composed_delay", [])[0]; o = find(m, "service_occupancy", [])[0]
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
        T = {k: set() for k in leads}; G = {k: set() for k in leads}; first = {k: None for k in leads}
        with open(f) as fh:
            next(fh)
            for line in fh:
                p = line.split(",", 4)
                if p[3] not in leads: continue
                t = int(p[0])
                if t < t0 or t > end: continue
                cc = line.rstrip("\n").split(",")
                if cc[21] == "1":
                    T[p[3]].add(t); G[p[3]].add(cc[8])
                    if first[p[3]] is None: first[p[3]] = t - t0
        w = end - t0 + 1
        cov = st.mean(100.0 * len(T[k]) / w for k in leads)
        gen = st.mean(len(G[k]) for k in leads)
        runs = os.path.basename(rd)
        rows.append((name, runs, c["compute_ms_mean"], c["compute_ms_p95"], 100 * o["superseded_fraction"], w, gen, cov, [first[k] for k in leads]))
rows.sort(key=lambda r: r[7])
print("arm        run     exec mean  p95   superseded%  window  generation steps seen  share of ticks with a forecast  first forecast tick per lead")
for r in rows:
    print(f"{r[0]:10s} {r[1]:7s} {r[2]:7.1f} {r[3]:6.1f} {r[4]:9.1f} {r[5]:7d} {r[6]:12.1f} {r[7]:20.1f}   {r[8]}")
xs = [r[4] for r in rows]; ys = [r[7] for r in rows]
mx, my = st.mean(xs), st.mean(ys)
num = sum((a - mx) * (b - my) for a, b in zip(xs, ys)); den = (sum((a - mx) ** 2 for a in xs) * sum((b - my) ** 2 for b in ys)) ** 0.5
print("correlation of share with superseded%:", round(num / den, 2))
xs = [r[2] for r in rows]; mx = st.mean(xs)
num = sum((a - mx) * (b - my) for a, b in zip(xs, ys)); den = (sum((a - mx) ** 2 for a in xs) * sum((b - my) ** 2 for b in ys)) ** 0.5
print("correlation of share with mean execution time:", round(num / den, 2))
